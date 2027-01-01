// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Async Linux companion serial trunk (`tokio` + `tokio-serial`) with hardware `RTS`/`CTS` flow
//! control, four-timestamp `Ping`/`Pong` `ClockSync` scheduling, `50 Hz` `CompanionCommand`
//! streaming, `250 Hz` `McuTelemetry` decoding, and deterministic `LinkHealthState` reporting.
//!
//! Defaults to `/dev/ttyAMA3` (`ARK Just A Pi` CM5 `UART3` on the 40-pin carrier header) at
//! `921,600` bps (`8N1`, `FlowControl::Hardware`) and remains portable via `--serial-port`
//! (e.g. `/dev/ttyTHS0` on `ARK Just A Jetson`) and `--baud` (`921_600..=3_000_000`).

use std::fmt;
use std::net::{IpAddr, SocketAddr};
use std::path::PathBuf;
use std::pin::Pin;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use bbcore::{COMPANION_TIMEOUT_US, mode_is_finite};
use bbdrv::ina238::PowerTelemetry;
use bbwire::{
    ArmRequestFrame, ClockSync, CompanionCommand, CompanionFrame, CompanionMode,
    DEFAULT_HELLO_INTERVAL_US, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US, DEFAULT_MAX_SYNC_AGE_US,
    DEFAULT_TRUNK_BAUD, DecodeError, EncodeError, HelloFrame, ImuTelemetry, JointTelemetry,
    MAX_COBS_BODY_LEN, MAX_JOINTS, MAX_TRUNK_BAUD, MAX_WIRE_FRAME_LEN, MIN_TRUNK_BAUD, McuFrame,
    McuFrameDecoder, McuTelemetry, ParamLoadStatus, ParamSnapshot, PingFrame, VehicleDomain,
    encode_companion_frame, is_valid_trunk_baud, scale_interval_upper_bound_us, seq_is_newer,
};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt, ReadBuf};
use tokio::sync::{Notify, broadcast, watch};
use tokio::task::JoinHandle;
use tokio::time::{Instant, MissedTickBehavior};
use tokio_serial::{
    ClearBuffer, DataBits, FlowControl, Parity, SerialPort, SerialPortBuilder, SerialStream,
    StopBits,
};

static SESSION_NONCE_COUNTER: AtomicU32 = AtomicU32::new(1);

fn next_companion_session_nonce() -> u32 {
    let seq = SESSION_NONCE_COUNTER.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0u32, |d| d.subsec_nanos());
    let mixed = nanos
        .wrapping_mul(0x9E37_79B9)
        .rotate_left(13)
        .wrapping_add(pid.rotate_left(7))
        .wrapping_add(seq.wrapping_mul(0x85EB_CA6B));
    if mixed == 0 { 1 } else { mixed }
}

/// Default Linux companion UART device path on `ARK Just A Pi` (Raspberry Pi CM5 `UART3`).
pub const DEFAULT_SERIAL_PORT: &str = "/dev/ttyAMA3";

/// Default `Ping` `ClockSync` cadence (`25_000 us` = `40 Hz`).
pub const DEFAULT_PING_INTERVAL_US: u64 = 25_000;

/// Default `CompanionCommand` TX cadence (`20_000 us` = `50 Hz`).
pub const DEFAULT_COMMAND_INTERVAL_US: u64 = 20_000;

/// Default bounded async TX write timeout (`50_000 us` = `50 ms`) so a stalled `CTS` line cannot
/// wedge graceful task shutdown or health transitions.
pub const DEFAULT_WRITE_TIMEOUT_US: u64 = 50_000;

/// Default telemetry tap ring capacity (`4096` events = `~16 s` of `250 Hz` telemetry) used when
/// `--mcap-out` or `--foxglove-listen` is given.
pub const DEFAULT_TAP_CAPACITY: usize = 4096;

/// Default MAVLink system id recorded in `.mcap` vehicle metadata (`--sysid`).
pub const DEFAULT_SYSID: u8 = 1;

/// Bounded ring capacity of in-flight `(ping_seq, t1_companion_tx_us)` observations awaiting `Pong`.
pub const MAX_INFLIGHT_PINGS: usize = 16;

/// Allowed MCU task-scheduling skew (`20_000 us` = `20 ms`) when comparing `McuTelemetry.uptime_us`
/// (sampled in the `1 kHz` loop every `4 ms`) against priority `Pong` TX timestamps (`t2` / `t3`)
/// to detect sub-`200 ms` MCU reboots without false-triggering on `Pong`-ahead-of-telemetry order.
const MCU_TASK_SKEW_TOLERANCE_US: u64 = 20_000;

/// High-level companion-to-MCU trunk lifecycle state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkHealthState {
    /// Zero valid wire frames have been decoded from the MCU since trunk startup.
    Connecting,
    /// Fresh MCU frames are arriving within `stale_timeout_us`, awaiting initial `ClockSync` lock.
    Syncing,
    /// Fresh MCU frames are arriving within `stale_timeout_us` and `ClockSync::is_locked()`.
    Healthy,
    /// Previously active trunk has exceeded `stale_timeout_us` (`> 200_000 us`) without any valid
    /// MCU frame, or the underlying byte stream hit EOF / fatal I/O closure.
    Stale,
}

/// Configuration for [`open_serial_trunk`], [`spawn_serial_trunk`], and [`spawn_companion_trunk_io`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TrunkConfig {
    pub serial_port: String,
    pub baud_rate: u32,
    pub ping_interval_us: u64,
    pub command_interval_us: u64,
    pub stale_timeout_us: u64,
    pub max_rtt_us: u64,
    pub max_slew_us: u64,
    pub write_timeout_us: u64,
    pub duration_ms: Option<u64>,
    /// Opt-in Gate-3 bench mode: stages `50 Hz` [`CompanionMode::HoldPosition`] commands once
    /// `ClockSync` locks while keeping default `bbnav trunk` startup strictly passive.
    pub bench_hold: bool,
    /// Ring capacity of the opt-in [`TrunkTapEvent`] tap; `None` publishes nothing.
    pub tap_capacity: Option<usize>,
    /// `--mcap-out`: record the tap to this `.mcap` file.
    pub mcap_out: Option<PathBuf>,
    /// `--foxglove-listen`: serve the tap read-only over the Foxglove WebSocket protocol.
    pub foxglove_listen: Option<SocketAddr>,
    /// `--sysid`: MAVLink system id (`1..=255`, restricted to `1..=254` when `--mavlink-udp` is set).
    pub sysid: u8,
    /// `--mavlink-udp`: optional local bind `ip:port` for the `LinkTier::DirectBench` MAVLink v2 UDP edge.
    pub mavlink_udp: Option<String>,
    /// `--mavlink-allow-network-bind`: explicit opt-in required to bind `--mavlink-udp` on a
    /// non-loopback address (`#41`, telemetry-only).
    pub mavlink_allow_network_bind: bool,
    /// `--mavlink-peer`: optional initial outbound destination `ip:port` for `--mavlink-udp` telemetry.
    pub mavlink_peer: Option<SocketAddr>,
    /// `--policy-onnx`: optional path to a `MuJoCo MJX` `.onnx` locomotion policy (paired with
    /// `--policy-config`; mutually exclusive with `--bench-hold` and `--mavlink-udp`).
    pub policy_onnx: Option<PathBuf>,
    /// `--policy-config`: optional path to the JSON `bbpolicy::PolicyConfig` paired with
    /// `--policy-onnx`.
    pub policy_config: Option<PathBuf>,
    /// `--bblink-ipc`: optional path to vehicle `bblink` `0600` Unix stream IPC socket (paired
    /// with `--bblink-client-key` and `--bblink-server-pubkey`; mutually exclusive with
    /// `--bench-hold` and `--mavlink-udp`, combinable with `--policy-onnx` + `--policy-config`).
    pub bblink_ipc: Option<PathBuf>,
    /// `--bblink-client-key`: path to `0600` 32-byte raw `Ed25519` client seed paired with
    /// `--bblink-ipc`.
    pub bblink_client_key: Option<PathBuf>,
    /// `--bblink-server-pubkey`: 64-hex-character `Ed25519` public key of the local vehicle
    /// `bblink` server paired with `--bblink-ipc`.
    pub bblink_server_pubkey: Option<String>,
    /// `--dxl-serial`: optional Linux FTDI `U2D2` USB serial device path (e.g. `/dev/ttyUSB0`)
    /// enabling the single-process `100 Hz` `Biped` `JointBus` runner (mutually exclusive with
    /// `--bench-hold` and `--mavlink-udp`; combinable with `--policy-onnx`/`--policy-config`,
    /// `--bblink-ipc`, `--mcap-out`, and `--foxglove-listen`, or standalone passive soak).
    pub dxl_serial: Option<String>,
}

impl Default for TrunkConfig {
    fn default() -> Self {
        Self {
            serial_port: DEFAULT_SERIAL_PORT.to_string(),
            baud_rate: DEFAULT_TRUNK_BAUD,
            ping_interval_us: DEFAULT_PING_INTERVAL_US,
            command_interval_us: DEFAULT_COMMAND_INTERVAL_US,
            stale_timeout_us: COMPANION_TIMEOUT_US,
            max_rtt_us: DEFAULT_MAX_RTT_US,
            max_slew_us: DEFAULT_MAX_SLEW_US,
            write_timeout_us: DEFAULT_WRITE_TIMEOUT_US,
            duration_ms: None,
            bench_hold: false,
            tap_capacity: None,
            mcap_out: None,
            foxglove_listen: None,
            sysid: DEFAULT_SYSID,
            mavlink_udp: None,
            mavlink_allow_network_bind: false,
            mavlink_peer: None,
            policy_onnx: None,
            policy_config: None,
            bblink_ipc: None,
            bblink_client_key: None,
            bblink_server_pubkey: None,
            dxl_serial: None,
        }
    }
}

impl TrunkConfig {
    /// Validates serial path, baud bounds (`921_600..=3_000_000`), non-zero scheduler intervals,
    /// and any `--mavlink-udp` / `--mavlink-allow-network-bind` / `--mavlink-peer` policy bounds.
    pub fn validate(&self) -> Result<(), String> {
        if self.serial_port.trim().is_empty() {
            return Err("serial_port must not be empty".to_string());
        }
        if !is_valid_trunk_baud(self.baud_rate) {
            return Err(format!(
                "baud_rate {} out of supported range [{MIN_TRUNK_BAUD}, {MAX_TRUNK_BAUD}]",
                self.baud_rate
            ));
        }
        if self.ping_interval_us == 0 {
            return Err("ping_interval_us must be > 0".to_string());
        }
        if self.command_interval_us == 0 {
            return Err("command_interval_us must be > 0".to_string());
        }
        if self.stale_timeout_us == 0 {
            return Err("stale_timeout_us must be > 0".to_string());
        }
        if self.max_rtt_us == 0 {
            return Err("max_rtt_us must be > 0".to_string());
        }
        if self.write_timeout_us == 0 {
            return Err("write_timeout_us must be > 0".to_string());
        }
        if self.duration_ms == Some(0) {
            return Err("duration_ms must be > 0 when specified".to_string());
        }
        if self.tap_capacity == Some(0) {
            return Err("tap_capacity must be > 0 when specified".to_string());
        }
        if self.sysid == 0 {
            return Err("sysid must be in 1..=255".to_string());
        }
        match self.mavlink_udp.as_deref() {
            None => {
                if self.mavlink_allow_network_bind {
                    return Err("--mavlink-allow-network-bind requires --mavlink-udp".to_string());
                }
                if self.mavlink_peer.is_some() {
                    return Err("--mavlink-peer requires --mavlink-udp".to_string());
                }
            }
            Some(udp_addr) => {
                if self.bench_hold {
                    return Err("--bench-hold cannot be combined with --mavlink-udp".to_string());
                }
                if self.sysid == u8::MAX {
                    return Err("sysid must be in 1..=254 when --mavlink-udp is set".to_string());
                }
                let bind = crate::mavlink::MavlinkUdpBind::resolve(
                    udp_addr,
                    self.mavlink_allow_network_bind,
                )
                .map_err(|e| e.to_string())?;
                if let Some(peer) = self.mavlink_peer {
                    if peer.port() == 0 {
                        return Err("--mavlink-peer port must be > 0".to_string());
                    }
                    let ip = peer.ip();
                    let canonical = ip.to_canonical();
                    if canonical.is_unspecified()
                        || canonical.is_multicast()
                        || matches!(canonical, IpAddr::V4(v4) if v4.is_broadcast())
                    {
                        return Err(format!(
                            "--mavlink-peer '{peer}' must be a unicast non-unspecified IP address"
                        ));
                    }
                    if bind.addr().is_ipv4() != peer.is_ipv4() {
                        return Err(format!(
                            "--mavlink-peer '{peer}' IP family does not match --mavlink-udp '{}'",
                            bind.addr()
                        ));
                    }
                    if bind.ingress() == crate::mavlink::EdgeIngress::LoopbackTrusted
                        && !crate::mavlink::is_strict_loopback_ip(ip)
                    {
                        return Err(format!(
                            "--mavlink-peer '{peer}' must be loopback when --mavlink-udp '{}' is loopback",
                            bind.addr()
                        ));
                    }
                }
            }
        }
        if self.policy_onnx.is_some() != self.policy_config.is_some() {
            return Err("--policy-onnx and --policy-config must be specified together".to_string());
        }
        if self.policy_onnx.is_some() {
            if self.bench_hold {
                return Err("--policy-onnx cannot be combined with --bench-hold".to_string());
            }
            if self.mavlink_udp.is_some() {
                return Err("--policy-onnx cannot be combined with --mavlink-udp".to_string());
            }
        }
        let bblink_count = usize::from(self.bblink_ipc.is_some())
            + usize::from(self.bblink_client_key.is_some())
            + usize::from(self.bblink_server_pubkey.is_some());
        if bblink_count != 0 && bblink_count != 3 {
            return Err(
                "--bblink-ipc, --bblink-client-key, and --bblink-server-pubkey must be specified together"
                    .to_string(),
            );
        }
        if let (Some(ipc_path), Some(key_path), Some(pubkey_hex)) = (
            &self.bblink_ipc,
            &self.bblink_client_key,
            &self.bblink_server_pubkey,
        ) {
            if ipc_path.as_os_str().is_empty() {
                return Err("--bblink-ipc path must not be empty".to_string());
            }
            if self.bench_hold {
                return Err("--bblink-ipc cannot be combined with --bench-hold".to_string());
            }
            if self.mavlink_udp.is_some() {
                return Err("--bblink-ipc cannot be combined with --mavlink-udp".to_string());
            }
            if self.sysid == u8::MAX {
                return Err("sysid must be in 1..=254 when --bblink-ipc is set".to_string());
            }
            let _ = crate::bblink_ipc::parse_pubkey_hex(pubkey_hex)?;
            let _ = crate::bblink_ipc::load_0600_client_key(key_path)?;
        }
        if let Some(dxl_path) = &self.dxl_serial {
            if dxl_path.trim().is_empty() {
                return Err("--dxl-serial must not be empty".to_string());
            }
            if self.bench_hold {
                return Err("--dxl-serial cannot be combined with --bench-hold".to_string());
            }
            if self.mavlink_udp.is_some() {
                return Err("--dxl-serial cannot be combined with --mavlink-udp".to_string());
            }
        }
        Ok(())
    }
}

/// Parses CLI arguments for
/// `bbnav trunk [--serial-port <path>] [--baud <bps>] [--duration-ms <N>] [--bench-hold]
/// [--mcap-out <path>] [--foxglove-listen <ip:port>] [--sysid <1..=255>]
/// [--mavlink-udp <ip:port>] [--mavlink-allow-network-bind] [--mavlink-peer <ip:port>]`.
pub fn parse_trunk_args(args: &[String]) -> Result<TrunkConfig, String> {
    let mut cfg = TrunkConfig::default();
    let mut iter = args.iter();
    while let Some(flag) = iter.next() {
        match flag.as_str() {
            "--serial-port" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --serial-port".to_string());
                };
                cfg.serial_port.clone_from(val);
            }
            "--baud" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --baud".to_string());
                };
                cfg.baud_rate = val
                    .parse::<u32>()
                    .map_err(|e| format!("invalid --baud '{val}': {e}"))?;
            }
            "--duration-ms" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --duration-ms".to_string());
                };
                let ms = val
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --duration-ms '{val}': {e}"))?;
                cfg.duration_ms = Some(ms);
            }
            "--bench-hold" => {
                cfg.bench_hold = true;
            }
            "--mcap-out" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --mcap-out".to_string());
                };
                cfg.mcap_out = Some(PathBuf::from(val));
            }
            "--foxglove-listen" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --foxglove-listen".to_string());
                };
                cfg.foxglove_listen = Some(
                    val.parse::<SocketAddr>()
                        .map_err(|e| format!("invalid --foxglove-listen '{val}': {e}"))?,
                );
            }
            "--sysid" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --sysid".to_string());
                };
                cfg.sysid = val
                    .parse::<u8>()
                    .map_err(|e| format!("invalid --sysid '{val}': {e}"))?;
            }
            "--mavlink-udp" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --mavlink-udp".to_string());
                };
                cfg.mavlink_udp = Some(val.clone());
            }
            crate::mavlink::MAVLINK_NETWORK_BIND_FLAG => {
                cfg.mavlink_allow_network_bind = true;
            }
            "--mavlink-peer" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --mavlink-peer".to_string());
                };
                cfg.mavlink_peer = Some(
                    val.parse::<SocketAddr>()
                        .map_err(|e| format!("invalid --mavlink-peer '{val}': {e}"))?,
                );
            }
            "--policy-onnx" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --policy-onnx".to_string());
                };
                cfg.policy_onnx = Some(PathBuf::from(val));
            }
            "--policy-config" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --policy-config".to_string());
                };
                cfg.policy_config = Some(PathBuf::from(val));
            }
            "--bblink-ipc" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --bblink-ipc".to_string());
                };
                cfg.bblink_ipc = Some(PathBuf::from(val));
            }
            "--bblink-client-key" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --bblink-client-key".to_string());
                };
                cfg.bblink_client_key = Some(PathBuf::from(val));
            }
            "--bblink-server-pubkey" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --bblink-server-pubkey".to_string());
                };
                cfg.bblink_server_pubkey = Some(val.clone());
            }
            "--dxl-serial" => {
                let Some(val) = iter.next() else {
                    return Err("missing value for --dxl-serial".to_string());
                };
                cfg.dxl_serial = Some(val.clone());
            }
            unknown => {
                return Err(format!("unknown argument '{unknown}'"));
            }
        }
    }
    if cfg.mcap_out.is_some() || cfg.foxglove_listen.is_some() {
        cfg.tap_capacity = Some(DEFAULT_TAP_CAPACITY);
    }
    cfg.validate()?;
    Ok(cfg)
}

/// Errors produced when validating or opening the companion serial trunk.
#[derive(Debug)]
pub enum TrunkError {
    InvalidConfig(String),
    SerialOpen(tokio_serial::Error),
    Io(std::io::Error),
}

impl fmt::Display for TrunkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidConfig(msg) => write!(f, "invalid trunk configuration: {msg}"),
            Self::SerialOpen(err) => write!(f, "serial open failed: {err}"),
            Self::Io(err) => write!(f, "trunk I/O error: {err}"),
        }
    }
}

impl std::error::Error for TrunkError {}

/// Point-in-time snapshot of companion-to-MCU trunk health, `ClockSync` metrics, and wire counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrunkHealthSnapshot {
    pub state: LinkHealthState,
    pub transport_closed: bool,
    pub clock_locked: bool,
    pub offset_us: Option<i64>,
    pub last_rtt_us: Option<u64>,
    pub valid_clock_samples: u32,
    pub rejected_clock_samples: u32,
    pub rx_frames_ok: u64,
    pub rx_telemetry_frames: u64,
    pub rx_pong_frames: u64,
    pub rx_hello_frames: u64,
    pub rx_decode_errors: u64,
    pub rx_schema_mismatches: u64,
    pub rx_wrong_direction: u64,
    pub unmatched_pongs: u64,
    pub tx_pings_sent: u64,
    pub tx_hellos_sent: u64,
    pub tx_commands_sent: u64,
    pub tx_write_timeouts: u64,
    pub last_rx_age_us: Option<u64>,
    pub peer_build_id: Option<u64>,
    pub mcu_domain: Option<VehicleDomain>,
    pub mcu_param_status: Option<ParamLoadStatus>,
    pub mcu_crc_error_count: u32,
    pub mcu_schema_mismatch_count: u32,
    pub mcu_failsafe_count: u32,
    pub mcu_max_loop_dt_us: u16,
    pub mcu_imu_available: bool,
    pub mcu_imu_latest_ok: bool,
    pub mcu_imu_sample_age_us: Option<u64>,
    pub mcu_imu_fault_count: u32,
    pub power: PowerTelemetry,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct InflightPing {
    ping_seq: u32,
    t1_companion_tx_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct StagedCommand {
    revision: u64,
    staged_at_companion_us: u64,
    source_companion_us: u64,
    boot_session_epoch: Option<u64>,
    expires_at_companion_us: Option<u64>,
    mode: CompanionMode,
}

/// Atomic snapshot of the locked `ClockSync` offset, causal sample offset bounds, and sync anchor
/// exposed on [`TrunkStateObservation`] for conservative MCU-to-companion sample-time bounding
/// while keeping [`TrunkHealthSnapshot::offset_us`] as the filtered midpoint offset for reporting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockSyncBounds {
    /// Filtered MCU-minus-companion offset (`mcu_us - companion_us`).
    pub offset_us: i64,
    /// Latest accepted `Pong` causal offset interval `(t3 - t4, t2 - t1)` where
    /// `sample_min_offset_us <= true_offset_us <= sample_max_offset_us`.
    pub sample_offset_bounds_us: (i64, i64),
    /// Companion monotonic RX timestamp (`t4`) of the latest accepted `Pong`.
    pub last_accepted_t4_us: u64,
}

/// Clock domain of the newest [`JointTelemetry`] sample exposed on [`TrunkStateObservation`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointClockDomain {
    /// Timestamped on the MCU monotonic clock (`McuFrame::JointTelemetry` over `UART7`), requiring
    /// [`ClockSyncBounds`] translation into companion time.
    Mcu,
    /// Timestamped directly on the companion monotonic clock (local CM5 `U2D2` `JointBus`),
    /// validated directly against `now_companion_us` with no synthetic MCU clock offset.
    Companion,
}

/// Atomic point-in-time observation of the trunk's current MCU boot session, first `Loaded`
/// known-domain confirmation timestamp for that boot, newest `McuTelemetry` and `JointTelemetry`
/// samples (each paired with its companion monotonic receive timestamp and joint clock domain),
/// latched stop-event sequences (`ark_stop_event_seq`, `local_disarm_stop_seq`,
/// `local_posture_stop_seq`), locked `ClockSync` causal bounds, and link health snapshot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrunkStateObservation {
    pub boot_session_epoch: u64,
    pub clock_lock_epoch: u64,
    pub boot_loaded_confirmed_us: Option<u64>,
    pub telemetry: Option<(McuTelemetry, u64)>,
    pub telemetry_in_current_lock_session: bool,
    pub param_snapshot: Option<(ParamSnapshot, u64)>,
    pub joint_telemetry: Option<(JointTelemetry, u64)>,
    pub joint_telemetry_clock: Option<JointClockDomain>,
    pub clock_sync_bounds: Option<ClockSyncBounds>,
    pub health: TrunkHealthSnapshot,
    pub ark_stop_event_seq: u64,
    pub local_disarm_stop_seq: u64,
    pub local_posture_stop_seq: u64,
    pub walk_liveness_deadline_us: Option<u64>,
}

/// Snapshot of the most recently staged companion command on [`TrunkCommandHandle`], preserving
/// original `source_companion_us`, staging time, boot epoch, and optional absolute deadline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StagedCommandSnapshot {
    pub revision: u64,
    pub staged_at_companion_us: u64,
    pub source_companion_us: u64,
    pub boot_session_epoch: Option<u64>,
    pub expires_at_companion_us: Option<u64>,
    pub mode: CompanionMode,
}

/// Non-blocking tap payload carrying one `/joint/telemetry` sample (`100 Hz` local `U2D2`
/// `XL430` telemetry or MCU `JointTelemetry`) for `.mcap` and read-only Foxglove recording.
#[derive(Debug, Clone, PartialEq)]
pub struct JointTelemetryTap {
    pub tick_companion_us: u64,
    pub clock_offset_us: Option<i64>,
    pub uptime_us: u64,
    pub clock_domain: JointClockDomain,
    pub active_mask: u16,
    pub pos_rad: [Option<f32>; MAX_JOINTS],
    pub vel_rad_s: [Option<f32>; MAX_JOINTS],
    pub trq_nm: [Option<f32>; MAX_JOINTS],
    pub vbus_mv: [u16; 2],
    pub servo_vbus_mv: Option<[u16; MAX_JOINTS]>,
    pub temp_c: [i8; MAX_JOINTS],
    pub fault: [u8; MAX_JOINTS],
    pub supervisor_phase: Option<String>,
    pub latency_timer_ms: Option<u8>,
}

/// Non-blocking tap payload carrying one policy tick's observation (or fail-closed rejection)
/// for `/policy/observation`. Non-finite floats are stored as `None` so JSON serialization never
/// fails on faulted ticks.
#[derive(Debug, Clone, PartialEq)]
pub struct PolicyObservationTap {
    pub tick_companion_us: u64,
    pub clock_offset_us: Option<i64>,
    pub mcu_telemetry_uptime_us: Option<u64>,
    pub joint_telemetry_uptime_us: Option<u64>,
    pub active_mask: u16,
    pub gravity_flu: Option<[Option<f32>; 3]>,
    pub body_rates_flu: Option<[Option<f32>; 3]>,
    pub twist_flu: Option<[Option<f32>; 3]>,
    pub q_delta_rad: Option<Vec<Option<f32>>>,
    pub dq_rad_s: Option<Vec<Option<f32>>>,
    pub prev_action: Option<Vec<Option<f32>>>,
    pub flat: Option<Vec<Option<f32>>>,
    pub reject_reason: Option<String>,
}

/// Non-blocking tap payload carrying one policy tick's action, target, inference latency, and
/// fail-closed rejection status for `/policy/action`.
#[derive(Debug, Clone, PartialEq)]
pub struct PolicyActionTap {
    pub tick_companion_us: u64,
    pub clock_offset_us: Option<i64>,
    pub active_mask: u16,
    pub raw_action: Option<Vec<Option<f32>>>,
    pub clamped_action: Option<Vec<Option<f32>>>,
    pub q_target_rad: Option<[Option<f32>; MAX_JOINTS]>,
    pub inference_us: u32,
    pub applied: bool,
    pub reject_reason: Option<String>,
}

/// Deterministic companion-side wire protocol & `ClockSync` state machine.
/// One item published on the opt-in trunk tap (`telemetry-mcap`). Publishing never awaits a
/// consumer: a lagging receiver loses its oldest items and learns how many from
/// [`broadcast::error::RecvError::Lagged`].
#[derive(Debug, Clone, PartialEq)]
pub enum TrunkTapEvent {
    /// A decoded [`McuTelemetry`] frame, stamped with its companion receive time and the
    /// `ClockSync` offset (`mcu_us - companion_us`) in force when it was decoded, if locked.
    Telemetry {
        rx_companion_us: u64,
        clock_offset_us: Option<i64>,
        telemetry: McuTelemetry,
    },
    /// A [`CompanionCommand`] whose wire write completed.
    CommandSent {
        tx_companion_us: u64,
        clock_offset_us: Option<i64>,
        command: CompanionCommand,
    },
    /// A [`TrunkHealthSnapshot`] published by the writer task after each tick.
    Health {
        companion_us: u64,
        health: TrunkHealthSnapshot,
    },
    /// A policy tick observation (or fail-closed input rejection) for `/policy/observation`.
    PolicyObservation(Arc<PolicyObservationTap>),
    /// A policy tick action / target / fail-closed rejection for `/policy/action`.
    PolicyAction(Arc<PolicyActionTap>),
    /// A joint telemetry sample (per-servo kinematics, voltage, temperature, faults) for
    /// `/joint/telemetry`.
    JointTelemetry(Arc<JointTelemetryTap>),
    /// A session-validated read-only [`ParamSnapshot`] decoded for `/mcu/param_snapshot`.
    ParamSnapshot {
        rx_companion_us: u64,
        clock_offset_us: Option<i64>,
        snapshot: ParamSnapshot,
    },
}

/// Maximum companion-clock elapsed age (`199_980 us`) whose `100 ppm` skew upper bound remains
/// `<= COMPANION_TIMEOUT_US` (`200_000 us`).
pub const ARM_INTENT_MAX_COMPANION_AGE_US: u64 = 199_980;

const _: () = {
    assert!(scale_interval_upper_bound_us(ARM_INTENT_MAX_COMPANION_AGE_US) == COMPANION_TIMEOUT_US);
    assert!(
        scale_interval_upper_bound_us(ARM_INTENT_MAX_COMPANION_AGE_US + 1) > COMPANION_TIMEOUT_US
    );
};

/// Bounded non-zero overflow padding (`MAX_COBS_BODY_LEN + 1` bytes of `0xFF`) followed by a
/// `0x00` frame delimiter. Emitted before the next wire frame after any aborted partial write or
/// TX purge so an MCU [`bbwire::CompanionFrameDecoder`] holding `1..=MAX_COBS_BODY_LEN` partial
/// bytes (including a complete COBS body missing only its trailing `0x00`) deterministically
/// overflows (`DecodeError::FrameOverflow`) and resets before decoding the next legitimate frame.
const COBS_ABORT_RESYNC_LEN: usize = MAX_COBS_BODY_LEN + 2;
const COBS_ABORT_RESYNC: [u8; COBS_ABORT_RESYNC_LEN] = {
    let mut buf = [0xFFu8; COBS_ABORT_RESYNC_LEN];
    buf[COBS_ABORT_RESYNC_LEN - 1] = 0x00;
    buf
};

static NEXT_CORE_INSTANCE_ID: AtomicU64 = AtomicU64::new(1);

/// Validated, single-use one-shot arm-request submission bound to its originating
/// [`CompanionTrunkCore`] instance, submission timestamp, `clock_lock_epoch`, and
/// `boot_session_epoch`.
///
/// Construct exclusively via [`CompanionTrunkCore::begin_arm_request`] and consume once in
/// [`CompanionTrunkCore::encode_arm_request`] so an unlocked, pre-lock, cross-core, or
/// already-encoded intent cannot be forged, replayed, or revived after a lock transition or
/// reboot.
///
/// Attempting to reuse an already-encoded intent fails at compile time:
///
/// ```compile_fail
/// use bbnav::{CompanionTrunkCore, ArmRequestIntent};
/// fn reuse(core: &mut CompanionTrunkCore, intent: ArmRequestIntent) {
///     let mut buf = [0u8; 256];
///     let _ = core.encode_arm_request(1_000, intent, &mut buf);
///     let _ = core.encode_arm_request(2_000, intent, &mut buf);
/// }
/// ```
#[derive(Debug, PartialEq, Eq)]
pub struct ArmRequestIntent {
    core_instance_id: u64,
    requested_at_companion_us: u64,
    clock_lock_epoch: u64,
    boot_session_epoch: u64,
    arm_cancel_epoch: u64,
    expires_at_companion_us: Option<u64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ArmWriteGuard {
    core_instance_id: u64,
    requested_at_companion_us: u64,
    clock_lock_epoch: u64,
    boot_session_epoch: u64,
    arm_cancel_epoch: u64,
    expires_at_companion_us: Option<u64>,
}

impl ArmRequestIntent {
    /// Original monotonic companion submission timestamp captured by
    /// [`CompanionTrunkCore::begin_arm_request`].
    #[inline]
    #[must_use]
    pub const fn requested_at_companion_us(&self) -> u64 {
        self.requested_at_companion_us
    }

    /// Continuous `ClockSync` lock epoch active when this intent was submitted.
    #[inline]
    #[must_use]
    pub const fn clock_lock_epoch(&self) -> u64 {
        self.clock_lock_epoch
    }

    /// MCU boot session epoch active when this intent was submitted.
    #[inline]
    #[must_use]
    pub const fn boot_session_epoch(&self) -> u64 {
        self.boot_session_epoch
    }

    /// Optional absolute companion monotonic expiry timestamp (`now_us >= exp` discards at
    /// dispatch).
    #[inline]
    #[must_use]
    pub const fn expires_at_companion_us(&self) -> Option<u64> {
        self.expires_at_companion_us
    }

    #[inline]
    #[must_use]
    const fn write_guard(&self) -> ArmWriteGuard {
        ArmWriteGuard {
            core_instance_id: self.core_instance_id,
            requested_at_companion_us: self.requested_at_companion_us,
            clock_lock_epoch: self.clock_lock_epoch,
            boot_session_epoch: self.boot_session_epoch,
            arm_cancel_epoch: self.arm_cancel_epoch,
            expires_at_companion_us: self.expires_at_companion_us,
        }
    }
}

#[derive(Debug)]
enum PowerSource {
    Fixed(PowerTelemetry),
    Watch(watch::Receiver<PowerTelemetry>),
}

impl PowerSource {
    fn current(&self) -> PowerTelemetry {
        match self {
            Self::Fixed(power) => *power,
            Self::Watch(rx) => *rx.borrow(),
        }
    }
}

#[derive(Debug)]
pub struct CompanionTrunkCore {
    core_instance_id: u64,
    arm_cancel_epoch: u64,
    decoder: McuFrameDecoder<MAX_COBS_BODY_LEN>,
    clock_sync: ClockSync,
    clock_lock_epoch: u64,
    clock_lock_started_companion_us: Option<u64>,
    last_accepted_pong: Option<(u32, u64)>,
    stale_timeout_us: u64,
    max_rtt_us: u64,
    max_slew_us: u64,
    session_nonce: u32,
    last_hello_tx_companion_us: Option<u64>,
    peer_hello: Option<HelloFrame>,
    last_boot_hello: Option<(u32, u64)>,
    prior_valid_clock_samples: u32,
    prior_rejected_clock_samples: u32,
    inflight_pings: [Option<InflightPing>; MAX_INFLIGHT_PINGS],
    inflight_next_idx: usize,
    next_ping_seq: u32,
    next_cmd_seq: u32,
    next_arm_seq: Option<u32>,
    last_rx_companion_us: Option<u64>,
    stale_invalidated: bool,
    pending_stale_tx_purge: bool,
    stale_purge_epoch: u64,
    boot_session_epoch: u64,
    last_mcu_telem_uptime_us: Option<u64>,
    last_pong_mcu_t3_us: Option<u64>,
    stream_closed: bool,
    latest_telemetry: Option<McuTelemetry>,
    latest_telemetry_rx_companion_us: Option<u64>,
    latest_telemetry_lock_epoch: Option<u64>,
    latest_telemetry_param_epoch: Option<u64>,
    latest_param_snapshot: Option<ParamSnapshot>,
    latest_param_snapshot_rx_companion_us: Option<u64>,
    param_snapshot_epoch: u64,
    latest_joint_telemetry: Option<JointTelemetry>,
    latest_joint_telemetry_rx_companion_us: Option<u64>,
    latest_joint_telemetry_clock: Option<JointClockDomain>,
    current_boot_loaded_confirmed_us: Option<u64>,
    power: PowerSource,
    rx_frames_ok: u64,
    rx_telemetry_frames: u64,
    rx_pong_frames: u64,
    rx_hello_frames: u64,
    rx_decode_errors: u64,
    rx_schema_mismatches: u64,
    rx_wrong_direction: u64,
    unmatched_pongs: u64,
    tx_pings_sent: u64,
    tx_hellos_sent: u64,
    tx_commands_sent: u64,
    tx_arm_requests_sent: u64,
    tx_write_timeouts: u64,
    tap: Option<broadcast::Sender<TrunkTapEvent>>,
    pending_tap_command: Option<(CompanionCommand, Option<i64>)>,
    last_tap_health_us: u64,
    last_tap_policy_us: u64,
    last_tap_joint_us: u64,
    ark_stop_event_seq: u64,
    local_disarm_stop_seq: u64,
    local_posture_stop_seq: u64,
    walk_liveness_deadline_us: Option<(u64, u64)>,
}

impl CompanionTrunkCore {
    #[must_use]
    pub const fn new(stale_timeout_us: u64, max_rtt_us: u64, max_slew_us: u64) -> Self {
        Self::with_session_nonce(stale_timeout_us, max_rtt_us, max_slew_us, 1)
    }

    #[must_use]
    pub const fn with_session_nonce(
        stale_timeout_us: u64,
        max_rtt_us: u64,
        max_slew_us: u64,
        session_nonce: u32,
    ) -> Self {
        Self {
            core_instance_id: 0,
            arm_cancel_epoch: 0,
            decoder: McuFrameDecoder::new(),
            clock_sync: ClockSync::new(max_rtt_us, max_slew_us),
            clock_lock_epoch: 0,
            clock_lock_started_companion_us: None,
            last_accepted_pong: None,
            stale_timeout_us,
            max_rtt_us,
            max_slew_us,
            session_nonce: if session_nonce == 0 { 1 } else { session_nonce },
            last_hello_tx_companion_us: None,
            peer_hello: None,
            last_boot_hello: None,
            prior_valid_clock_samples: 0,
            prior_rejected_clock_samples: 0,
            inflight_pings: [None; MAX_INFLIGHT_PINGS],
            inflight_next_idx: 0,
            next_ping_seq: 1,
            next_cmd_seq: 0,
            next_arm_seq: None,
            last_rx_companion_us: None,
            stale_invalidated: false,
            pending_stale_tx_purge: false,
            stale_purge_epoch: 0,
            boot_session_epoch: 0,
            last_mcu_telem_uptime_us: None,
            last_pong_mcu_t3_us: None,
            stream_closed: false,
            latest_telemetry: None,
            latest_telemetry_rx_companion_us: None,
            latest_telemetry_lock_epoch: None,
            latest_telemetry_param_epoch: None,
            latest_param_snapshot: None,
            latest_param_snapshot_rx_companion_us: None,
            param_snapshot_epoch: 0,
            latest_joint_telemetry: None,
            latest_joint_telemetry_rx_companion_us: None,
            latest_joint_telemetry_clock: None,
            current_boot_loaded_confirmed_us: None,
            power: PowerSource::Fixed(PowerTelemetry::Unavailable),
            rx_frames_ok: 0,
            rx_telemetry_frames: 0,
            rx_pong_frames: 0,
            rx_hello_frames: 0,
            rx_decode_errors: 0,
            rx_schema_mismatches: 0,
            rx_wrong_direction: 0,
            unmatched_pongs: 0,
            tx_pings_sent: 0,
            tx_hellos_sent: 0,
            tx_commands_sent: 0,
            tx_arm_requests_sent: 0,
            tx_write_timeouts: 0,
            tap: None,
            pending_tap_command: None,
            last_tap_health_us: 0,
            last_tap_policy_us: 0,
            last_tap_joint_us: 0,
            ark_stop_event_seq: 0,
            local_disarm_stop_seq: 0,
            local_posture_stop_seq: 0,
            walk_liveness_deadline_us: None,
        }
    }

    #[inline]
    #[must_use]
    const fn clock_lock_epoch(&self) -> u64 {
        self.clock_lock_epoch
    }

    #[inline]
    #[must_use]
    const fn stale_purge_epoch(&self) -> u64 {
        self.stale_purge_epoch
    }

    #[inline]
    #[must_use]
    const fn boot_session_epoch(&self) -> u64 {
        self.boot_session_epoch
    }

    #[inline]
    #[must_use]
    const fn has_pending_stale_tx_purge(&self) -> bool {
        self.pending_stale_tx_purge && !self.stream_closed
    }

    #[inline]
    #[must_use]
    const fn next_stale_deadline_us(&self) -> Option<u64> {
        if self.stream_closed || self.stale_invalidated {
            None
        } else if let Some(last_rx_us) = self.last_rx_companion_us {
            Some(
                last_rx_us
                    .saturating_add(self.stale_timeout_us)
                    .saturating_add(1),
            )
        } else {
            None
        }
    }

    #[inline]
    fn take_pending_stale_tx_purge(&mut self) -> bool {
        let pending = self.has_pending_stale_tx_purge();
        self.pending_stale_tx_purge = false;
        pending
    }

    #[inline]
    #[must_use]
    pub const fn session_nonce(&self) -> u32 {
        self.session_nonce
    }

    #[inline]
    #[must_use]
    pub const fn peer_hello(&self) -> Option<HelloFrame> {
        self.peer_hello
    }

    /// Most recently decoded [`JointTelemetry`] frame for the current MCU boot session, if any.
    #[inline]
    #[must_use]
    pub const fn latest_joint_telemetry(&self) -> Option<JointTelemetry> {
        self.latest_joint_telemetry
    }

    #[inline]
    #[must_use]
    pub const fn is_hello_due(&self, now_companion_us: u64) -> bool {
        match self.last_hello_tx_companion_us {
            None => true,
            Some(last_tx_us) => {
                now_companion_us.saturating_sub(last_tx_us) >= DEFAULT_HELLO_INTERVAL_US
            }
        }
    }

    fn invalidate_clock_session(&mut self) {
        self.prior_valid_clock_samples = self
            .prior_valid_clock_samples
            .saturating_add(self.clock_sync.valid_samples());
        self.prior_rejected_clock_samples = self
            .prior_rejected_clock_samples
            .saturating_add(self.clock_sync.rejected_samples());
        self.clock_sync = ClockSync::new(self.max_rtt_us, self.max_slew_us);
        self.clock_lock_started_companion_us = None;
        self.last_accepted_pong = None;
        self.peer_hello = None;
        self.inflight_pings = [None; MAX_INFLIGHT_PINGS];
    }

    /// Invalidates clock synchronization, per-boot MCU clock watermarks, and cached per-boot MCU
    /// telemetry observations (`latest_telemetry`, `mcu_domain`, `mcu_param_status`) upon a
    /// detected MCU boot/session change so a newly booted MCU never inherits the previous boot's
    /// clock lock or parameter diagnosis.
    fn invalidate_boot_session(&mut self) {
        self.invalidate_clock_session();
        self.next_arm_seq = None;
        self.last_mcu_telem_uptime_us = None;
        self.last_pong_mcu_t3_us = None;
        self.latest_telemetry = None;
        self.latest_telemetry_rx_companion_us = None;
        self.latest_telemetry_lock_epoch = None;
        self.latest_telemetry_param_epoch = None;
        self.latest_param_snapshot = None;
        self.latest_param_snapshot_rx_companion_us = None;
        self.param_snapshot_epoch = 0;
        self.latest_joint_telemetry = None;
        self.latest_joint_telemetry_rx_companion_us = None;
        self.latest_joint_telemetry_clock = None;
        self.current_boot_loaded_confirmed_us = None;
        self.boot_session_epoch = self.boot_session_epoch.wrapping_add(1);
        self.ark_stop_event_seq = self.ark_stop_event_seq.wrapping_add(1);
        self.walk_liveness_deadline_us = None;
    }

    /// Invalidates any prior `ClockSync` lock and pre-stale `Ping` correlation slots once the
    /// session crosses `stale_timeout_us` (`> 200_000 us`), and expires `ClockSync` lock back to
    /// `Syncing` if no valid `Pong` has been accepted within `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`)
    /// even while `McuTelemetry` or over-RTT `Pong` frames keep transport RX alive.
    /// Attaches the opt-in tap that decoded telemetry, sent commands and writer-tick health are
    /// published to.
    pub fn set_tap(&mut self, tap: broadcast::Sender<TrunkTapEvent>) {
        self.tap = Some(tap);
    }

    /// Returns `true` iff an opt-in telemetry tap is attached to this trunk core.
    #[inline]
    #[must_use]
    pub const fn has_tap(&self) -> bool {
        self.tap.is_some()
    }

    fn publish_tap(&self, event: TrunkTapEvent) {
        if let Some(tap) = &self.tap {
            // `broadcast::Sender::send` never waits; `Err` only means no receiver is attached.
            let _ = tap.send(event);
        }
    }

    fn locked_clock_offset_us(&self) -> Option<i64> {
        if self.clock_sync.is_locked() {
            self.clock_sync.offset_us()
        } else {
            None
        }
    }

    /// Publishes `snapshot` on the tap as [`TrunkTapEvent::Health`]. Health has two producers
    /// (reader on EOF, writer every tick); callers sample `companion_us` while holding the core
    /// lock, and the stamp never moves backwards, so `/trunk/health` stays monotonic.
    pub fn publish_tap_health(&mut self, companion_us: u64, health: TrunkHealthSnapshot) {
        let companion_us = companion_us.max(self.last_tap_health_us);
        self.last_tap_health_us = companion_us;
        self.publish_tap(TrunkTapEvent::Health {
            companion_us,
            health,
        });
    }

    /// Publishes one `/policy/observation` event onto the opt-in tap with a monotonic companion
    /// timestamp. Does zero work when no tap is attached.
    pub fn publish_tap_policy_observation(
        &mut self,
        companion_us: u64,
        build: impl FnOnce(u64, Option<i64>) -> PolicyObservationTap,
    ) {
        if self.tap.is_none() {
            return;
        }
        let stamp_us = companion_us.max(self.last_tap_policy_us);
        self.last_tap_policy_us = stamp_us;
        let offset = self.locked_clock_offset_us();
        let mut payload = build(stamp_us, offset);
        payload.tick_companion_us = stamp_us;
        payload.clock_offset_us = offset;
        self.publish_tap(TrunkTapEvent::PolicyObservation(Arc::new(payload)));
    }

    /// Publishes one `/policy/action` event onto the opt-in tap with a monotonic companion
    /// timestamp. Does zero work when no tap is attached.
    pub fn publish_tap_policy_action(
        &mut self,
        companion_us: u64,
        build: impl FnOnce(u64, Option<i64>) -> PolicyActionTap,
    ) {
        if self.tap.is_none() {
            return;
        }
        let stamp_us = companion_us.max(self.last_tap_policy_us);
        self.last_tap_policy_us = stamp_us;
        let offset = self.locked_clock_offset_us();
        let mut payload = build(stamp_us, offset);
        payload.tick_companion_us = stamp_us;
        payload.clock_offset_us = offset;
        self.publish_tap(TrunkTapEvent::PolicyAction(Arc::new(payload)));
    }

    /// Publishes one `/joint/telemetry` event onto the opt-in tap with a monotonic companion
    /// timestamp. Does zero work when no tap is attached.
    pub fn publish_tap_joint_telemetry(
        &mut self,
        companion_us: u64,
        build: impl FnOnce(u64, Option<i64>) -> JointTelemetryTap,
    ) {
        if self.tap.is_none() {
            return;
        }
        let stamp_us = companion_us.max(self.last_tap_joint_us);
        self.last_tap_joint_us = stamp_us;
        let offset = self.locked_clock_offset_us();
        let mut payload = build(stamp_us, offset);
        payload.tick_companion_us = stamp_us;
        payload.clock_offset_us = offset;
        self.publish_tap(TrunkTapEvent::JointTelemetry(Arc::new(payload)));
    }

    /// Publishes a locally sampled companion-clock [`JointTelemetry`] snapshot (e.g. from the
    /// single-process Linux `U2D2` runner) tagged with [`JointClockDomain::Companion`].
    pub fn publish_local_joint_telemetry(&mut self, jt: JointTelemetry, rx_companion_us: u64) {
        self.latest_joint_telemetry = Some(jt);
        self.latest_joint_telemetry_rx_companion_us = Some(rx_companion_us);
        self.latest_joint_telemetry_clock = Some(JointClockDomain::Companion);
    }

    pub(crate) fn record_local_disarm_stop(&mut self) {
        self.local_disarm_stop_seq = self.local_disarm_stop_seq.wrapping_add(1);
        self.walk_liveness_deadline_us = None;
    }

    pub(crate) fn record_local_posture_stop(&mut self) {
        self.local_posture_stop_seq = self.local_posture_stop_seq.wrapping_add(1);
        self.walk_liveness_deadline_us = None;
    }

    pub(crate) fn set_walk_liveness_deadline(&mut self, boot_epoch: u64, deadline_us: Option<u64>) {
        if boot_epoch != self.boot_session_epoch {
            return;
        }
        self.walk_liveness_deadline_us = deadline_us.map(|dl| (boot_epoch, dl));
    }

    pub fn expire_if_stale(&mut self, now_companion_us: u64) {
        if !self.stale_invalidated
            && let Some(last_rx_us) = self.last_rx_companion_us
            && now_companion_us.saturating_sub(last_rx_us) > self.stale_timeout_us
        {
            self.invalidate_clock_session();
            self.stale_invalidated = true;
            self.ark_stop_event_seq = self.ark_stop_event_seq.wrapping_add(1);
            if !self.stream_closed {
                self.stale_purge_epoch = self.stale_purge_epoch.wrapping_add(1);
                self.pending_stale_tx_purge = true;
            }
            return;
        }
        // shortcut: a CTS-only stall (RX alive, our TX blocked) is bounded here only by the sync-age lock lapse, which stops new command encoding 1 s after the last accepted Pong and requests no TX purge; frames already handed to the OS stay queued until a bounded 50 ms write timeout calls on_tx_discard (clearing the OS output queue on a serial port), and bbnav enforces no queue-size cap (if ~4 KiB were queued, it would drain in ~44 ms at 921,600 baud with CTS held asserted); lock loss stops new command frames only: on release a queued command still within its 200 ms producer age remains eligible under the mux's usual source-freshness and RC/authority rules (a fresh-source HoldPosition with no RC override retakes CompanionAutonomous), while one past its producer window is dropped and the mux stays in P4 until a fresh command after re-lock (#35); upgrade to a purge on lock lapse if resuming on a pre-lapse command is not acceptable, or if the MCU ever acts on a frame without a producer-age check
        if let Some(last_t4_us) = self.clock_sync.last_accepted_t4_us()
            && now_companion_us.saturating_sub(last_t4_us) > DEFAULT_MAX_SYNC_AGE_US
        {
            self.clock_sync.clear_lock();
            self.clock_lock_started_companion_us = None;
            self.last_accepted_pong = None;
            self.ark_stop_event_seq = self.ark_stop_event_seq.wrapping_add(1);
        }
    }

    /// Returns `true` iff the companion holds a live MCU `Hello` and fresh `ClockSync`-accepted
    /// `Pong` evidence at `now_companion_us`.
    #[must_use]
    pub fn has_fresh_accepted_sync(&mut self, now_companion_us: u64) -> bool {
        self.expire_if_stale(now_companion_us);
        !self.stream_closed && self.peer_hello.is_some() && self.last_accepted_pong.is_some()
    }

    fn ensure_core_instance_id(&mut self) -> u64 {
        if self.core_instance_id == 0 {
            self.core_instance_id = NEXT_CORE_INSTANCE_ID.fetch_add(1, Ordering::Relaxed);
        }
        self.core_instance_id
    }

    /// Captures a validated, single-use one-shot [`ArmRequestIntent`] at
    /// `requested_at_companion_us` bound to this [`CompanionTrunkCore`] instance and its current
    /// continuous `clock_lock_epoch` and `boot_session_epoch`.
    ///
    /// Returns `None` when no live MCU `Hello` and fresh `ClockSync`-accepted `Pong` exist at
    /// `requested_at_companion_us`, or when `requested_at_companion_us` predates the start of the
    /// current continuous clock lock (preventing backdating or reviving a pre-lock/pre-relock
    /// intent).
    #[must_use]
    pub fn begin_arm_request(
        &mut self,
        requested_at_companion_us: u64,
    ) -> Option<ArmRequestIntent> {
        self.begin_arm_request_inner(requested_at_companion_us, None)
    }

    /// Captures a one-shot [`ArmRequestIntent`] carrying an absolute companion monotonic expiry
    /// timestamp `expires_at_companion_us`. Returns `None` immediately when
    /// `requested_at_companion_us >= expires_at_companion_us`; at trunk dispatch, any intent with
    /// `now_companion_us >= expires_at_companion_us` is discarded with zero wire frame emitted.
    #[must_use]
    pub fn begin_arm_request_before(
        &mut self,
        requested_at_companion_us: u64,
        expires_at_companion_us: u64,
    ) -> Option<ArmRequestIntent> {
        self.begin_arm_request_inner(requested_at_companion_us, Some(expires_at_companion_us))
    }

    /// Invalidates all previously captured [`ArmRequestIntent`]s and active [`ArmWriteGuard`]s
    /// (called when a superseding stop or disconnect cancels any queued or in-flight Arm).
    pub fn cancel_arm_requests(&mut self) {
        self.arm_cancel_epoch = self.arm_cancel_epoch.wrapping_add(1);
    }

    fn begin_arm_request_inner(
        &mut self,
        requested_at_companion_us: u64,
        expires_at_companion_us: Option<u64>,
    ) -> Option<ArmRequestIntent> {
        if expires_at_companion_us.is_some_and(|exp| requested_at_companion_us >= exp) {
            return None;
        }
        if !self.has_fresh_accepted_sync(requested_at_companion_us) {
            return None;
        }
        let lock_started_us = self.clock_lock_started_companion_us?;
        if requested_at_companion_us < lock_started_us {
            return None;
        }
        let core_instance_id = self.ensure_core_instance_id();
        Some(ArmRequestIntent {
            core_instance_id,
            requested_at_companion_us,
            clock_lock_epoch: self.clock_lock_epoch,
            boot_session_epoch: self.boot_session_epoch,
            arm_cancel_epoch: self.arm_cancel_epoch,
            expires_at_companion_us,
        })
    }

    fn is_arm_write_guard_valid(&mut self, now_companion_us: u64, guard: ArmWriteGuard) -> bool {
        if guard
            .expires_at_companion_us
            .is_some_and(|exp| now_companion_us >= exp)
        {
            return false;
        }
        if !self.has_fresh_accepted_sync(now_companion_us) {
            return false;
        }
        if self.core_instance_id == 0 || guard.core_instance_id != self.core_instance_id {
            return false;
        }
        if guard.clock_lock_epoch != self.clock_lock_epoch
            || guard.boot_session_epoch != self.boot_session_epoch
            || guard.arm_cancel_epoch != self.arm_cancel_epoch
        {
            return false;
        }
        if guard.requested_at_companion_us > now_companion_us {
            return false;
        }
        scale_interval_upper_bound_us(now_companion_us - guard.requested_at_companion_us)
            <= COMPANION_TIMEOUT_US
    }

    /// Returns `true` iff `intent` was issued by this core and remains valid for encoding at
    /// `now_companion_us`: originating core instance, same continuous `clock_lock_epoch` and
    /// `boot_session_epoch`, fresh accepted sync, non-future submission time, and skew-bounded
    /// intent age `<= COMPANION_TIMEOUT_US` (`200_000 us`).
    #[must_use]
    pub fn is_arm_intent_valid(
        &mut self,
        now_companion_us: u64,
        intent: &ArmRequestIntent,
    ) -> bool {
        self.is_arm_write_guard_valid(now_companion_us, intent.write_guard())
    }

    fn arm_write_guard_deadline_us(&self, guard: ArmWriteGuard) -> Option<u64> {
        let intent_exp = guard
            .requested_at_companion_us
            .saturating_add(ARM_INTENT_MAX_COMPANION_AGE_US)
            .saturating_add(1);
        let sync_exp = self
            .clock_sync
            .last_accepted_t4_us()?
            .saturating_add(DEFAULT_MAX_SYNC_AGE_US)
            .saturating_add(1);
        let mut deadline = intent_exp.min(sync_exp);
        if let Some(exp) = guard.expires_at_companion_us {
            deadline = deadline.min(exp);
        }
        Some(deadline)
    }

    /// Cumulative one-shot [`ArmRequestFrame`] packets written to the wire.
    #[inline]
    #[must_use]
    pub const fn tx_arm_requests_sent(&self) -> u64 {
        self.tx_arm_requests_sent
    }

    /// Encodes a COBS-framed [`CompanionFrame::Hello`] advertising this companion's protocol
    /// version, schema hash, build ID, and session nonce.
    ///
    /// Call [`Self::note_hello_sent`] once the wire write completes.
    pub fn encode_hello<'a>(
        &mut self,
        now_companion_us: u64,
        out: &'a mut [u8],
    ) -> Result<&'a [u8], EncodeError> {
        self.expire_if_stale(now_companion_us);
        let frame = CompanionFrame::Hello(HelloFrame::current(self.session_nonce));
        encode_companion_frame(&frame, out)
    }

    /// Records completion of an outbound `Hello` wire write at `sent_companion_us`.
    pub fn note_hello_sent(&mut self, sent_companion_us: u64) {
        self.last_hello_tx_companion_us = Some(sent_companion_us);
        self.tx_hellos_sent = self.tx_hellos_sent.saturating_add(1);
    }

    /// Encodes a COBS-framed `Ping` stamped at `now_companion_us` (`t1`) and stages `(ping_seq, t1)`
    /// in the bounded in-flight correlation ring.
    ///
    /// Call [`Self::note_ping_sent`] once the wire write completes, or [`Self::abort_last_ping`]
    /// if the write times out / fails before delivery.
    pub fn encode_ping<'a>(
        &mut self,
        now_companion_us: u64,
        out: &'a mut [u8],
    ) -> Result<&'a [u8], EncodeError> {
        self.expire_if_stale(now_companion_us);
        let ping_seq = self.next_ping_seq;
        let frame = CompanionFrame::Ping(PingFrame {
            ping_seq,
            t1_companion_tx_us: now_companion_us,
        });
        let wire = encode_companion_frame(&frame, out)?;
        self.next_ping_seq = self.next_ping_seq.wrapping_add(1);
        self.inflight_pings[self.inflight_next_idx] = Some(InflightPing {
            ping_seq,
            t1_companion_tx_us: now_companion_us,
        });
        self.inflight_next_idx = (self.inflight_next_idx + 1) % MAX_INFLIGHT_PINGS;
        Ok(wire)
    }

    /// Records completion of an outbound `Ping` wire write.
    pub fn note_ping_sent(&mut self) {
        self.tx_pings_sent = self.tx_pings_sent.saturating_add(1);
    }

    /// Revokes the most recently staged `InflightPing` when its wire write failed or timed out.
    pub fn abort_last_ping(&mut self) {
        let aborted_seq = self.next_ping_seq.wrapping_sub(1);
        for slot in &mut self.inflight_pings {
            if slot.is_some_and(|candidate| candidate.ping_seq == aborted_seq) {
                *slot = None;
            }
        }
    }

    /// Encodes a COBS-framed `CompanionCommand` stamped at `now_companion_us` in the MCU monotonic
    /// clock domain. See [`Self::encode_command_with_source`] and [`Self::encode_command_staged`]
    /// when preserving an earlier stick origin or staging timestamp across delayed delivery.
    pub fn encode_command<'a>(
        &mut self,
        now_companion_us: u64,
        mode: CompanionMode,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>, EncodeError> {
        self.encode_command_staged(
            now_companion_us,
            now_companion_us,
            now_companion_us,
            mode,
            out,
        )
    }

    /// Encodes a COBS-framed `CompanionCommand` staged at `now_companion_us` with explicit
    /// setpoint/stick origin `source_companion_us`.
    pub fn encode_command_with_source<'a>(
        &mut self,
        now_companion_us: u64,
        source_companion_us: u64,
        mode: CompanionMode,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>, EncodeError> {
        self.encode_command_staged(
            now_companion_us,
            now_companion_us,
            source_companion_us,
            mode,
            out,
        )
    }

    /// Encodes a COBS-framed `CompanionCommand` stamped in the MCU monotonic clock domain,
    /// returning `Ok(None)` if the session is closed/stale, `ClockSync` is unlocked or has gone
    /// `> DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`) without an accepted `Pong`,
    /// `staged_at_companion_us > now_companion_us`, `source_companion_us > staged_at_companion_us`,
    /// `mode` contains non-finite (`NaN` / `Inf`) setpoints, the skew-bounded producer update has
    /// aged past `COMPANION_TIMEOUT_US` (`200_000 us`), or `staged_at_companion_us` (or a
    /// non-teleop `source_companion_us`) has a negative lower-bound MCU timestamp under
    /// [`ClockSync::companion_to_mcu_lower_bound_us`].
    ///
    /// Carries conservative lower-bound `producer_mcu_us` alongside skew-inflated relative
    /// `source_age_us` (`scale_interval_upper_bound_us(staged_at_companion_us - source_companion_us)`),
    /// ensuring neither asymmetric `Ping`/`Pong` delays nor fast/slow companion crystals allow
    /// `200 ms` producer failsafe or `300 ms` teleop stick deadman to slip past physical time.
    ///
    /// On the early-expiry side (`modelled`), for a single unrefreshed command staged at
    /// `staged_at_companion_us >= t4` within `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`), both
    /// conservative deductions (`d_rev_mcu + max(0, (t3 - t4) - offset_us) + 25 + skew_bound_us(sync_age) + skew_bound_us(source_age_raw)`,
    /// with the `t3` floor only reducing shortfall and lag zero when `t3 - t4` controls) and actual
    /// relative `±MAX_CLOCK_SKEW_PPM` (`±100 ppm`) MCU oscillator gain across `sync_age` (`<= 100 us`)
    /// and the remaining `200..300 ms` hold contribute. Because [`Self::expire_if_stale`] clears the
    /// `ClockSync` lock on any `> DEFAULT_MAX_SYNC_AGE_US` gap before observing the next `Pong`,
    /// under `DEFAULT_MAX_RTT_US = 5_000 us`, `DEFAULT_MAX_SLEW_US = 500 us`, no unreset clock step,
    /// and bounded MCU ISR turnaround (`<= 1_000 us`), effective delay
    /// `max(d_rev_mcu, Delta(t4) - offset_us) <= 5_001 us`; for a source within the remaining
    /// freshness window (`source_age_raw + hold <= 300_000 us` for teleop / `<= 200_000 us` for
    /// non-teleop; an already-expired teleop stick with `source_age_raw > 300_000 us` encodes its
    /// inflated `source_age_us` and clamps immediately on arrival with no remaining hold window),
    /// `skew_bound_us(source_age_raw) + delta_hold <= 31 us` keeps modelled single-packet early
    /// expiry within one conservative budget of `<= 5_285 us` (`5.285 ms`, including rounding; e.g.,
    /// `5_204 us` early on the `d_fwd = 1 us`, `d_rev = 4_999 us`, `+80 ppm` `HoldPosition` trace).
    /// Call [`Self::note_command_sent`] with the local write-completion timestamp once the wire
    /// write completes.
    pub fn encode_command_staged<'a>(
        &mut self,
        now_companion_us: u64,
        staged_at_companion_us: u64,
        source_companion_us: u64,
        mode: CompanionMode,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>, EncodeError> {
        self.expire_if_stale(now_companion_us);
        if self.stream_closed
            || !mode_is_finite(&mode)
            || staged_at_companion_us > now_companion_us
            || source_companion_us > staged_at_companion_us
        {
            return Ok(None);
        }
        let producer_age_us =
            scale_interval_upper_bound_us(now_companion_us.saturating_sub(staged_at_companion_us));
        if producer_age_us > COMPANION_TIMEOUT_US {
            return Ok(None);
        }
        let Some(peer_hello) = self.peer_hello else {
            return Ok(None);
        };
        let Some(producer_mcu_us) = self
            .clock_sync
            .companion_to_mcu_lower_bound_us(staged_at_companion_us)
        else {
            return Ok(None);
        };

        let source_age_us = scale_interval_upper_bound_us(
            staged_at_companion_us.saturating_sub(source_companion_us),
        );
        if matches!(
            mode,
            CompanionMode::Disarmed
                | CompanionMode::HoldPosition
                | CompanionMode::AutonomousVelocity { .. }
                | CompanionMode::LeggedJointTargets(_)
                | CompanionMode::BellyFlopPerch
        ) {
            let total_source_age_us =
                scale_interval_upper_bound_us(now_companion_us.saturating_sub(source_companion_us));
            if total_source_age_us > COMPANION_TIMEOUT_US
                || self
                    .clock_sync
                    .companion_to_mcu_lower_bound_us(source_companion_us)
                    .is_none()
            {
                return Ok(None);
            }
        }

        let cmd_seq = self.next_cmd_seq.wrapping_add(1);
        let cmd = CompanionCommand {
            seq: cmd_seq,
            mcu_session_nonce: peer_hello.session_nonce,
            producer_mcu_us,
            source_age_us,
            mode,
        };
        let wire = encode_companion_frame(&CompanionFrame::Command(cmd), out)?;
        self.next_cmd_seq = cmd_seq;
        self.pending_tap_command = self
            .tap
            .is_some()
            .then_some((cmd, self.locked_clock_offset_us()));
        Ok(Some(wire))
    }

    /// Records completion of an outbound `CompanionCommand` wire write at `sent_companion_us`.
    pub fn note_command_sent(&mut self, sent_companion_us: u64) {
        self.tx_commands_sent = self.tx_commands_sent.saturating_add(1);
        if let Some((command, clock_offset_us)) = self.pending_tap_command.take() {
            self.publish_tap(TrunkTapEvent::CommandSent {
                tx_companion_us: sent_companion_us,
                clock_offset_us,
                command,
            });
        }
    }

    /// Consumes a validated single-use [`ArmRequestIntent`] created by [`Self::begin_arm_request`]
    /// on this core and encodes one Wire v7 [`CompanionFrame::ArmRequest`], preserving the
    /// original submission timestamp `intent.requested_at_companion_us()`.
    ///
    /// Returns `Ok(None)` if the intent belongs to a different core, the session is closed or
    /// stale, the submitting `clock_lock_epoch` or `boot_session_epoch` no longer matches, the
    /// intent predates the active lock or is in the future, or its skew-bounded age exceeds
    /// `COMPANION_TIMEOUT_US` (`200_000 us`).
    pub fn encode_arm_request<'a>(
        &mut self,
        now_companion_us: u64,
        intent: ArmRequestIntent,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>, EncodeError> {
        if !self.is_arm_intent_valid(now_companion_us, &intent) {
            return Ok(None);
        }
        let Some(peer_hello) = self.peer_hello else {
            return Ok(None);
        };
        let Some((sync_ping_seq, sync_t3_mcu_us)) = self.last_accepted_pong else {
            return Ok(None);
        };
        let Some(timestamp_us) = self
            .clock_sync
            .companion_to_mcu_lower_bound_us(intent.requested_at_companion_us)
        else {
            return Ok(None);
        };

        let arm_seq = self.next_arm_seq.map_or(1, |s| s.wrapping_add(1));
        let req = ArmRequestFrame {
            seq: arm_seq,
            mcu_session_nonce: peer_hello.session_nonce,
            timestamp_us,
            sync_ping_seq,
            sync_t3_mcu_us,
        };
        let wire = encode_companion_frame(&CompanionFrame::ArmRequest(req), out)?;
        self.next_arm_seq = Some(arm_seq);
        Ok(Some(wire))
    }

    /// Records completion of an outbound `ArmRequestFrame` wire write.
    pub fn note_arm_request_sent(&mut self) {
        self.tx_arm_requests_sent = self.tx_arm_requests_sent.saturating_add(1);
    }

    /// Ingests an arbitrary COBS byte slice stamped with companion monotonic receive timestamp
    /// `rx_companion_us` (`t4`), returning the freshest `McuTelemetry` decoded in this slice.
    ///
    /// Echoed companion-originated frames (`CompanionFrame`), pre-deserialize version/schema
    /// mismatches, and ignored pre-`Hello` or mismatched-nonce `ParamSnapshot` frames **never**
    /// advance `rx_frames_ok`, refresh `last_rx_companion_us`, or clear stale invalidation.
    pub fn ingest_rx_bytes(&mut self, rx_companion_us: u64, bytes: &[u8]) -> Option<McuTelemetry> {
        let mut chunk_telemetry = None;

        for &byte in bytes {
            let Some(outcome) = self.decoder.push_byte(byte) else {
                continue;
            };

            match outcome {
                Ok(frame) => {
                    self.expire_if_stale(rx_companion_us);
                    if let McuFrame::ParamSnapshot(snap) = frame
                        && !self
                            .peer_hello
                            .is_some_and(|hello| hello.session_nonce == snap.session_nonce)
                    {
                        continue;
                    }
                    let had_deadline = self.next_stale_deadline_us().is_some();
                    self.rx_frames_ok = self.rx_frames_ok.saturating_add(1);
                    self.last_rx_companion_us = Some(rx_companion_us);
                    self.stale_invalidated = false;
                    if !had_deadline && self.next_stale_deadline_us().is_some() {
                        self.stale_purge_epoch = self.stale_purge_epoch.wrapping_add(1);
                    }

                    match frame {
                        McuFrame::Pong(pong) => {
                            self.rx_pong_frames = self.rx_pong_frames.saturating_add(1);
                            if self
                                .take_matching_inflight_ping(pong.ping_seq, pong.t1_companion_tx_us)
                            {
                                let regressed = self
                                    .last_pong_mcu_t3_us
                                    .is_some_and(|prev_t3| pong.t3_mcu_tx_us < prev_t3)
                                    || self.last_mcu_telem_uptime_us.is_some_and(|prev_up| {
                                        pong.t3_mcu_tx_us.saturating_add(MCU_TASK_SKEW_TOLERANCE_US)
                                            < prev_up
                                    });
                                if regressed {
                                    self.invalidate_boot_session();
                                    chunk_telemetry = None;
                                }
                                let was_locked = self.clock_sync.is_locked();
                                if self
                                    .clock_sync
                                    .observe(
                                        pong.t1_companion_tx_us,
                                        pong.t2_mcu_rx_us,
                                        pong.t3_mcu_tx_us,
                                        rx_companion_us,
                                    )
                                    .is_ok()
                                {
                                    self.last_pong_mcu_t3_us = Some(pong.t3_mcu_tx_us);
                                    self.last_accepted_pong =
                                        Some((pong.ping_seq, pong.t3_mcu_tx_us));
                                    if !was_locked && self.clock_sync.is_locked() {
                                        self.clock_lock_epoch =
                                            self.clock_lock_epoch.wrapping_add(1);
                                        self.clock_lock_started_companion_us =
                                            Some(rx_companion_us);
                                    }
                                }
                            } else {
                                self.unmatched_pongs = self.unmatched_pongs.saturating_add(1);
                            }
                        }
                        McuFrame::Telemetry(telem) => {
                            self.rx_telemetry_frames = self.rx_telemetry_frames.saturating_add(1);
                            let regressed = self
                                .last_mcu_telem_uptime_us
                                .is_some_and(|prev_up| telem.uptime_us < prev_up)
                                || self.last_pong_mcu_t3_us.is_some_and(|prev_t3| {
                                    telem.uptime_us.saturating_add(MCU_TASK_SKEW_TOLERANCE_US)
                                        < prev_t3
                                });
                            if regressed {
                                self.invalidate_boot_session();
                            }
                            let prev_telem = self.latest_telemetry;
                            let prev_armed = prev_telem.is_some_and(|prev| prev.armed);
                            let prev_loaded_biped = prev_telem.is_some_and(|prev| {
                                prev.param_status == ParamLoadStatus::Loaded
                                    && prev.domain == Some(VehicleDomain::Biped)
                            });
                            let cur_loaded_biped = telem.param_status == ParamLoadStatus::Loaded
                                && telem.domain == Some(VehicleDomain::Biped);
                            if telem.active_authority
                                == bbwire::ControlAuthority::DirectCrsfOverride
                                || telem.active_authority == bbwire::ControlAuthority::McuFailsafe
                                || (prev_armed && !telem.armed)
                                || (prev_loaded_biped && !cur_loaded_biped)
                            {
                                self.ark_stop_event_seq = self.ark_stop_event_seq.wrapping_add(1);
                            }
                            self.last_mcu_telem_uptime_us = Some(telem.uptime_us);
                            self.latest_telemetry = Some(telem);
                            self.latest_telemetry_rx_companion_us = Some(rx_companion_us);
                            self.latest_telemetry_lock_epoch = if self.clock_sync.is_locked() {
                                Some(self.clock_lock_epoch)
                            } else {
                                None
                            };
                            let matches_snapshot = self.latest_param_snapshot.is_none_or(|snap| {
                                telem.param_status == snap.param_status
                                    && telem.domain == snap.expected_domain()
                            });
                            self.latest_telemetry_param_epoch =
                                matches_snapshot.then_some(self.param_snapshot_epoch);
                            if telem.param_status == ParamLoadStatus::Loaded
                                && telem.domain.is_some()
                                && self.current_boot_loaded_confirmed_us.is_none()
                            {
                                self.current_boot_loaded_confirmed_us = Some(rx_companion_us);
                            }
                            chunk_telemetry = Some(telem);
                            self.publish_tap(TrunkTapEvent::Telemetry {
                                rx_companion_us,
                                clock_offset_us: self.locked_clock_offset_us(),
                                telemetry: telem,
                            });
                        }
                        McuFrame::Hello(hello) => {
                            self.rx_hello_frames = self.rx_hello_frames.saturating_add(1);
                            match self.last_boot_hello {
                                None => {
                                    // First-ever MCU Hello: retire any unbound ClockSync lock,
                                    // pre-Hello Ping correlations, and unbound pre-Hello boot
                                    // uptime/telemetry history before installing this peer so a
                                    // pre-Hello Pong or Telemetry from an earlier boot cannot pair
                                    // with this boot's nonce or trigger a false uptime regression
                                    // against this boot's first Pong/Telemetry.
                                    self.invalidate_boot_session();
                                    chunk_telemetry = None;
                                }
                                Some((prev_nonce, prev_build))
                                    if prev_nonce != hello.session_nonce
                                        || prev_build != hello.build_id =>
                                {
                                    self.invalidate_boot_session();
                                    chunk_telemetry = None;
                                    self.last_hello_tx_companion_us = None;
                                }
                                Some(_) => {}
                            }
                            self.peer_hello = Some(hello);
                            self.last_boot_hello = Some((hello.session_nonce, hello.build_id));
                            if let Some(mcu_floor) = hello.last_arm_seq
                                && self
                                    .next_arm_seq
                                    .is_none_or(|cur| seq_is_newer(mcu_floor, cur))
                            {
                                self.next_arm_seq = Some(mcu_floor);
                            }
                        }
                        McuFrame::JointTelemetry(jt) => {
                            let regressed = self
                                .last_mcu_telem_uptime_us
                                .is_some_and(|prev_up| jt.uptime_us < prev_up)
                                || self.last_pong_mcu_t3_us.is_some_and(|prev_t3| {
                                    jt.uptime_us.saturating_add(MCU_TASK_SKEW_TOLERANCE_US)
                                        < prev_t3
                                });
                            if regressed {
                                self.invalidate_boot_session();
                                chunk_telemetry = None;
                            }
                            self.last_mcu_telem_uptime_us = Some(jt.uptime_us);
                            self.latest_joint_telemetry = Some(jt);
                            self.latest_joint_telemetry_rx_companion_us = Some(rx_companion_us);
                            self.latest_joint_telemetry_clock = Some(JointClockDomain::Mcu);
                        }
                        McuFrame::ParamSnapshot(snap) => {
                            let changed = self
                                .latest_param_snapshot
                                .is_some_and(|prev| !prev.content_eq(&snap));
                            if changed {
                                self.param_snapshot_epoch =
                                    self.param_snapshot_epoch.wrapping_add(1);
                            } else if self.latest_param_snapshot.is_none()
                                && self.latest_telemetry.is_some_and(|telem| {
                                    telem.param_status != snap.param_status
                                        || telem.domain != snap.expected_domain()
                                })
                            {
                                self.latest_telemetry_param_epoch = None;
                            }
                            self.latest_param_snapshot = Some(snap);
                            self.latest_param_snapshot_rx_companion_us = Some(rx_companion_us);
                            self.publish_tap(TrunkTapEvent::ParamSnapshot {
                                rx_companion_us,
                                clock_offset_us: self.locked_clock_offset_us(),
                                snapshot: snap,
                            });
                        }
                    }
                }
                Err(err) => {
                    if err.is_protocol_mismatch() {
                        self.rx_schema_mismatches = self.rx_schema_mismatches.saturating_add(1);
                        if matches!(err, DecodeError::WrongDirection { .. }) {
                            self.rx_wrong_direction = self.rx_wrong_direction.saturating_add(1);
                        }
                    } else {
                        self.rx_decode_errors = self.rx_decode_errors.saturating_add(1);
                    }
                }
            }
        }

        chunk_telemetry
    }

    fn take_matching_inflight_ping(&mut self, ping_seq: u32, t1_companion_tx_us: u64) -> bool {
        for slot in &mut self.inflight_pings {
            if let Some(candidate) = *slot
                && candidate.ping_seq == ping_seq
                && candidate.t1_companion_tx_us == t1_companion_tx_us
            {
                *slot = None;
                return true;
            }
        }
        false
    }

    /// Records a bounded TX write timeout (e.g. prolonged `CTS` stall on the serial wire).
    pub fn note_tx_write_timeout(&mut self) {
        self.tx_write_timeouts = self.tx_write_timeouts.saturating_add(1);
    }

    /// Marks the underlying transport closed (EOF or fatal read/write I/O error) and invalidates
    /// clock lock state.
    pub fn note_stream_closed(&mut self) {
        self.stream_closed = true;
        self.pending_stale_tx_purge = false;
        self.invalidate_clock_session();
    }

    /// Synthesizes a point-in-time [`TrunkHealthSnapshot`] evaluated at `now_companion_us`.
    #[must_use]
    pub fn snapshot(&self, now_companion_us: u64) -> TrunkHealthSnapshot {
        let stale_by_age = self.last_rx_companion_us.is_some_and(|last_rx_us| {
            now_companion_us.saturating_sub(last_rx_us) > self.stale_timeout_us
        });
        let sync_stale_by_age = self
            .clock_sync
            .last_accepted_t4_us()
            .is_some_and(|t4_us| now_companion_us.saturating_sub(t4_us) > DEFAULT_MAX_SYNC_AGE_US);
        let effective_clock_locked = !self.stream_closed
            && !stale_by_age
            && !sync_stale_by_age
            && self.clock_sync.is_locked();
        let effective_offset_us = if effective_clock_locked {
            self.clock_sync.offset_us()
        } else {
            None
        };
        let effective_last_rtt_us = if effective_clock_locked {
            self.clock_sync.last_rtt_us()
        } else {
            None
        };

        let (state, last_rx_age_us) = match self.last_rx_companion_us {
            None => {
                let state = if self.stream_closed {
                    LinkHealthState::Stale
                } else {
                    LinkHealthState::Connecting
                };
                (state, None)
            }
            Some(last_rx_us) => {
                let age_us = now_companion_us.saturating_sub(last_rx_us);
                let state = if self.stream_closed || age_us > self.stale_timeout_us {
                    LinkHealthState::Stale
                } else if effective_clock_locked {
                    LinkHealthState::Healthy
                } else {
                    LinkHealthState::Syncing
                };
                (state, Some(age_us))
            }
        };

        let (
            mcu_domain,
            mcu_param_status,
            mcu_crc_error_count,
            mcu_schema_mismatch_count,
            mcu_failsafe_count,
            mcu_max_loop_dt_us,
            mcu_imu_available,
            mcu_imu_latest_ok,
            mcu_imu_sample_age_us,
            mcu_imu_fault_count,
        ) = match self.latest_telemetry {
            Some(t) => {
                let (avail, latest_ok, age_us) = match t.imu {
                    ImuTelemetry::Unavailable => (false, false, None),
                    ImuTelemetry::Sample {
                        sample_mcu_us,
                        latest_read_ok,
                        ..
                    } => (true, latest_read_ok, t.uptime_us.checked_sub(sample_mcu_us)),
                };
                (
                    (t.param_status == ParamLoadStatus::Loaded)
                        .then_some(t.domain)
                        .flatten(),
                    Some(t.param_status),
                    t.crc_error_count,
                    t.schema_mismatch_count,
                    t.failsafe_count,
                    t.max_loop_dt_us,
                    avail,
                    latest_ok,
                    age_us,
                    t.imu_fault_count,
                )
            }
            None => (None, None, 0, 0, 0, 0, false, false, None, 0),
        };

        TrunkHealthSnapshot {
            state,
            transport_closed: self.stream_closed,
            clock_locked: effective_clock_locked,
            offset_us: effective_offset_us,
            last_rtt_us: effective_last_rtt_us,
            valid_clock_samples: self
                .prior_valid_clock_samples
                .saturating_add(self.clock_sync.valid_samples()),
            rejected_clock_samples: self
                .prior_rejected_clock_samples
                .saturating_add(self.clock_sync.rejected_samples()),
            rx_frames_ok: self.rx_frames_ok,
            rx_telemetry_frames: self.rx_telemetry_frames,
            rx_pong_frames: self.rx_pong_frames,
            rx_hello_frames: self.rx_hello_frames,
            rx_decode_errors: self.rx_decode_errors,
            rx_schema_mismatches: self.rx_schema_mismatches,
            rx_wrong_direction: self.rx_wrong_direction,
            unmatched_pongs: self.rx_unmatched_pongs(),
            tx_pings_sent: self.tx_pings_sent,
            tx_hellos_sent: self.tx_hellos_sent,
            tx_commands_sent: self.tx_commands_sent,
            tx_write_timeouts: self.tx_write_timeouts,
            last_rx_age_us,
            peer_build_id: self.peer_hello.map(|h| h.build_id),
            mcu_domain,
            mcu_param_status,
            mcu_crc_error_count,
            mcu_schema_mismatch_count,
            mcu_failsafe_count,
            mcu_max_loop_dt_us,
            mcu_imu_available,
            mcu_imu_latest_ok,
            mcu_imu_sample_age_us,
            mcu_imu_fault_count,
            power: self.current_power(),
        }
    }

    #[inline]
    fn current_power(&self) -> PowerTelemetry {
        self.power.current()
    }

    /// Binds the companion-side `ARK 12S PAB` [`PowerTelemetry`] source read directly at every
    /// [`Self::snapshot`] construction without maintaining a separate stale cache.
    fn set_power_source(&mut self, power: PowerSource) {
        self.power = power;
    }

    /// Synthesizes an atomic [`TrunkStateObservation`] pairing the current `boot_session_epoch`,
    /// first `Loaded` known-domain confirmation timestamp for that boot, newest telemetry and
    /// joint-telemetry frames with companion receive timestamps, locked `ClockSync` causal bounds,
    /// and [`TrunkHealthSnapshot`].
    #[must_use]
    pub fn observe_state(&self, now_companion_us: u64) -> TrunkStateObservation {
        let health = self.snapshot(now_companion_us);
        let clock_sync_bounds = if health.clock_locked {
            match (
                self.clock_sync.offset_us(),
                self.clock_sync.sample_offset_bounds_us(),
                self.clock_sync.last_accepted_t4_us(),
            ) {
                (Some(offset_us), Some(sample_offset_bounds_us), Some(last_accepted_t4_us)) => {
                    Some(ClockSyncBounds {
                        offset_us,
                        sample_offset_bounds_us,
                        last_accepted_t4_us,
                    })
                }
                _ => None,
            }
        } else {
            None
        };
        let telemetry_matches_snapshot = self.latest_param_snapshot.is_none()
            || self.latest_telemetry_param_epoch == Some(self.param_snapshot_epoch);
        let observed_telemetry = if telemetry_matches_snapshot {
            self.latest_telemetry
                .zip(self.latest_telemetry_rx_companion_us)
        } else {
            None
        };
        let telemetry_in_current_lock_session = health.clock_locked
            && observed_telemetry.is_some()
            && self.latest_telemetry_lock_epoch == Some(self.clock_lock_epoch);
        let walk_liveness_deadline_us = self
            .walk_liveness_deadline_us
            .and_then(|(epoch, dl)| (epoch == self.boot_session_epoch).then_some(dl));
        TrunkStateObservation {
            boot_session_epoch: self.boot_session_epoch,
            clock_lock_epoch: self.clock_lock_epoch,
            boot_loaded_confirmed_us: self.current_boot_loaded_confirmed_us,
            telemetry: observed_telemetry,
            telemetry_in_current_lock_session,
            param_snapshot: self
                .latest_param_snapshot
                .zip(self.latest_param_snapshot_rx_companion_us),
            joint_telemetry: self
                .latest_joint_telemetry
                .zip(self.latest_joint_telemetry_rx_companion_us),
            joint_telemetry_clock: self.latest_joint_telemetry_clock,
            clock_sync_bounds,
            health,
            ark_stop_event_seq: self.ark_stop_event_seq,
            local_disarm_stop_seq: self.local_disarm_stop_seq,
            local_posture_stop_seq: self.local_posture_stop_seq,
            walk_liveness_deadline_us,
        }
    }

    const fn rx_unmatched_pongs(&self) -> u64 {
        self.unmatched_pongs
    }
}

/// Builds a validated `8N1` + hardware `RTS`/`CTS` [`SerialPortBuilder`] for `cfg`.
pub fn build_serial_port_builder(cfg: &TrunkConfig) -> Result<SerialPortBuilder, TrunkError> {
    cfg.validate().map_err(TrunkError::InvalidConfig)?;
    Ok(tokio_serial::new(&cfg.serial_port, cfg.baud_rate)
        .data_bits(DataBits::Eight)
        .parity(Parity::None)
        .stop_bits(StopBits::One)
        .flow_control(FlowControl::Hardware))
}

#[cfg(unix)]
fn enforce_exclusive_serial_stream(stream: &mut SerialStream) -> Result<(), TrunkError> {
    stream.set_exclusive(true).map_err(TrunkError::SerialOpen)
}

/// `true` when `err` is macOS's `ENOTTY` from setting a line speed and `path` is a pty slave
/// (`/dev/ttys` + digits). Real macOS adapters are `/dev/tty.*` / `/dev/cu.*` and never match.
#[cfg(any(target_os = "macos", test))]
fn is_macos_pty_speed_failure(path: &str, err: &tokio_serial::Error) -> bool {
    // shortcut: `serialport` keeps only nix's `ENOTTY` text, not the errno, so this matches the
    // text; the macOS pty test fails if a `serialport` upgrade changes it. Match the errno once
    // `serialport` exposes one.
    const ENOTTY_TEXT: &str = "Not a typewriter";
    let pty_slave = path
        .strip_prefix("/dev/ttys")
        .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()));
    pty_slave && err.kind() == tokio_serial::ErrorKind::Unknown && err.description == ENOTTY_TEXT
}

/// Opens the configured OS serial port (`8N1`, `FlowControl::Hardware`, exclusive lock on Unix) as
/// a non-blocking Tokio [`SerialStream`].
///
/// On macOS a pseudo-terminal rejects the line-speed ioctl with `ENOTTY`; for a pty-slave path
/// only, the open is retried once with the speed left unset (same `8N1`, RTS/CTS and lock).
pub fn open_serial_trunk(cfg: &TrunkConfig) -> Result<SerialStream, TrunkError> {
    let builder = build_serial_port_builder(cfg)?;
    let opened = SerialStream::open(&builder);
    #[cfg(target_os = "macos")]
    let opened = match opened {
        Err(e) if is_macos_pty_speed_failure(&cfg.serial_port, &e) => {
            SerialStream::open(&builder.baud_rate(0))
        }
        other => other,
    };
    let mut stream = opened.map_err(TrunkError::SerialOpen)?;
    #[cfg(unix)]
    enforce_exclusive_serial_stream(&mut stream)?;
    Ok(stream)
}

/// Drop guard signaling reader and writer tasks to exit whenever [`CompanionTrunkHandle`] is
/// dropped (e.g. when an owning CLI driver or caller cancels without awaiting
/// [`CompanionTrunkHandle::shutdown`]).
struct ShutdownOnDrop(watch::Sender<bool>);

/// The opt-in tap's sender plus the receiver created with it, which alone sees every event since
/// spawn; it goes to the first [`CompanionTrunkHandle::tap_receiver`] caller.
struct TrunkTap {
    tx: broadcast::Sender<TrunkTapEvent>,
    first_rx: Mutex<Option<broadcast::Receiver<TrunkTapEvent>>>,
}

impl Drop for ShutdownOnDrop {
    fn drop(&mut self) {
        let _ = self.0.send(true);
    }
}

/// Cloneable command & observation handle sharing the running trunk's clock, core lock, and
/// command channel while [`CompanionTrunkHandle`] retains exclusive task/shutdown ownership.
#[derive(Clone)]
pub struct TrunkCommandHandle {
    boot: Instant,
    core: Arc<Mutex<CompanionTrunkCore>>,
    next_cmd_revision: Arc<AtomicU64>,
    mode_tx: watch::Sender<Option<StagedCommand>>,
    pending_arm: Arc<Mutex<Option<ArmRequestIntent>>>,
    arm_wake: Arc<Notify>,
    purge_tx: watch::Sender<u64>,
    has_tap: bool,
}

impl TrunkCommandHandle {
    /// Returns `true` iff this trunk was spawned with an active telemetry tap.
    #[inline]
    #[must_use]
    pub const fn has_tap(&self) -> bool {
        self.has_tap
    }

    /// Publishes one `/policy/observation` event onto the opt-in tap with a monotonic companion
    /// timestamp. Performs zero work (does not lock the core or invoke `build`) when no tap is
    /// attached.
    pub fn publish_policy_observation(
        &self,
        build: impl FnOnce(u64, Option<i64>) -> PolicyObservationTap,
    ) {
        if !self.has_tap {
            return;
        }
        let mut guard = self
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let now_us = elapsed_us(self.boot);
        guard.publish_tap_policy_observation(now_us, build);
    }

    /// Publishes one `/policy/action` event onto the opt-in tap with a monotonic companion
    /// timestamp. Performs zero work (does not lock the core or invoke `build`) when no tap is
    /// attached.
    pub fn publish_policy_action(&self, build: impl FnOnce(u64, Option<i64>) -> PolicyActionTap) {
        if !self.has_tap {
            return;
        }
        let mut guard = self
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let now_us = elapsed_us(self.boot);
        guard.publish_tap_policy_action(now_us, build);
    }

    /// Updates the trunk's newest local companion-clock [`JointTelemetry`] snapshot (tagged
    /// [`JointClockDomain::Companion`]) for single-process `PolicySupervisor` fusion.
    pub fn update_local_joint_telemetry(&self, jt: JointTelemetry, rx_companion_us: u64) {
        let mut guard = self
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        guard.publish_local_joint_telemetry(jt, rx_companion_us);
    }

    /// Publishes one `/joint/telemetry` event onto the opt-in tap with a monotonic companion
    /// timestamp. Performs zero work when no tap is attached.
    pub fn publish_joint_telemetry(
        &self,
        build: impl FnOnce(u64, Option<i64>) -> JointTelemetryTap,
    ) {
        if !self.has_tap {
            return;
        }
        let mut guard = self
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let now_us = elapsed_us(self.boot);
        guard.publish_tap_joint_telemetry(now_us, build);
    }

    /// Returns the most recently staged companion command snapshot, if any.
    #[must_use]
    pub fn latest_staged_command(&self) -> Option<StagedCommandSnapshot> {
        self.mode_tx.borrow().map(|s| StagedCommandSnapshot {
            revision: s.revision,
            staged_at_companion_us: s.staged_at_companion_us,
            source_companion_us: s.source_companion_us,
            boot_session_epoch: s.boot_session_epoch,
            expires_at_companion_us: s.expires_at_companion_us,
            mode: s.mode,
        })
    }

    /// Latches a local posture-stop event and atomically clears any live `U2D2` `Walk` deadline
    /// under the same core lock so a concurrent [`Self::observe_state_and_staged`] snapshot never
    /// observes both a cleared deadline and an un-incremented stop sequence.
    pub fn record_local_posture_stop(&self) {
        self.core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .record_local_posture_stop();
    }

    /// Updates or clears the current live `U2D2` `Walk` liveness deadline bound to `boot_epoch`,
    /// distinguishing timely `Walk` refreshes from expiry of an individual older policy target.
    pub fn set_walk_liveness_deadline(&self, boot_epoch: u64, deadline_us: Option<u64>) {
        self.core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .set_walk_liveness_deadline(boot_epoch, deadline_us);
    }

    /// Atomically pairs the newest staged command snapshot with a causal-at-or-after
    /// [`TrunkStateObservation`] and companion timestamp `(now_companion_us, obs, staged)`.
    ///
    /// Reading `mode_tx` BEFORE locking `self.core` guarantees that any stop event latched in
    /// `self.core` prior to a superseding motion write in `mode_tx` is always observed in `obs`
    /// whenever that newer motion target is observed in `staged`.
    #[must_use]
    pub fn observe_state_and_staged(
        &self,
    ) -> (u64, TrunkStateObservation, Option<StagedCommandSnapshot>) {
        let staged = self.latest_staged_command();
        let guard = self
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let now_us = elapsed_us(self.boot);
        let obs = guard.observe_state(now_us);
        (now_us, obs, staged)
    }
    /// Returns the current timestamp in this trunk's companion monotonic microsecond domain.
    #[must_use]
    pub fn now_companion_us(&self) -> u64 {
        elapsed_us(self.boot)
    }

    /// Converts a Tokio [`Instant`] captured at or after trunk creation into this trunk's
    /// companion monotonic microsecond domain, returning `None` if `instant` precedes trunk
    /// creation.
    #[must_use]
    pub fn companion_us_at(&self, instant: Instant) -> Option<u64> {
        instant
            .checked_duration_since(self.boot)
            .map(|d| u64::try_from(d.as_micros()).unwrap_or(u64::MAX))
    }

    /// Atomically reads the trunk's current `boot_session_epoch`, newest telemetry frame (with its
    /// companion receive timestamp), and [`TrunkHealthSnapshot`] under one trunk lock.
    #[must_use]
    pub fn observe_state(&self) -> TrunkStateObservation {
        let guard = self
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        guard.observe_state(elapsed_us(self.boot))
    }

    /// Stages one fresh [`CompanionMode`] producer update with an explicit trunk-domain packet
    /// origin timestamp `source_companion_us` and no boot-session epoch tag.
    pub fn set_command_mode_at(&self, source_companion_us: u64, mode: CompanionMode) -> bool {
        let now_us = self.now_companion_us();
        self.stage_command(now_us, source_companion_us, None, mode)
    }

    /// Stages one fresh [`CompanionMode`] update bound to `boot_session_epoch`; the trunk writer
    /// rejects any mismatched epoch under the core lock before encoding and at each guarded
    /// nonblocking write poll.
    pub fn set_command_mode_for_boot(
        &self,
        boot_session_epoch: u64,
        source_companion_us: u64,
        mode: CompanionMode,
    ) -> bool {
        let now_us = self.now_companion_us();
        self.stage_command(now_us, source_companion_us, Some(boot_session_epoch), mode)
    }

    /// Stages one fresh [`CompanionMode`] update bound to `boot_session_epoch` and carrying an
    /// absolute companion expiry timestamp `expires_at_companion_us`.
    pub fn set_command_mode_for_boot_before(
        &self,
        boot_session_epoch: u64,
        source_companion_us: u64,
        expires_at_companion_us: u64,
        mode: CompanionMode,
    ) -> bool {
        let now_us = self.now_companion_us();
        self.stage_command_with_deadline(
            now_us,
            source_companion_us,
            Some(boot_session_epoch),
            Some(expires_at_companion_us),
            mode,
        )
    }

    /// Refreshes an already-active neutral hold/crouch keepalive mode without cancelling an
    /// in-flight `ArmRequestIntent` submitted after entering that neutral posture (`Disarmed`
    /// still always cancels any pending `Arm`).
    pub(crate) fn refresh_command_mode_for_boot(
        &self,
        boot_session_epoch: u64,
        source_companion_us: u64,
        mode: CompanionMode,
    ) -> bool {
        let now_us = self.now_companion_us();
        let cancel_arm = matches!(mode, CompanionMode::Disarmed);
        self.stage_command_inner(
            now_us,
            source_companion_us,
            Some(boot_session_epoch),
            None,
            mode,
            cancel_arm,
        )
    }

    pub(crate) fn stage_command(
        &self,
        now_us: u64,
        source_companion_us: u64,
        boot_session_epoch: Option<u64>,
        mode: CompanionMode,
    ) -> bool {
        self.stage_command_with_deadline(
            now_us,
            source_companion_us,
            boot_session_epoch,
            None,
            mode,
        )
    }

    pub(crate) fn stage_command_with_deadline(
        &self,
        now_us: u64,
        source_companion_us: u64,
        boot_session_epoch: Option<u64>,
        expires_at_companion_us: Option<u64>,
        mode: CompanionMode,
    ) -> bool {
        let cancel_arm = matches!(
            mode,
            CompanionMode::Disarmed | CompanionMode::BellyFlopPerch | CompanionMode::HoldPosition
        );
        self.stage_command_inner(
            now_us,
            source_companion_us,
            boot_session_epoch,
            expires_at_companion_us,
            mode,
            cancel_arm,
        )
    }

    fn stage_command_inner(
        &self,
        now_us: u64,
        source_companion_us: u64,
        boot_session_epoch: Option<u64>,
        expires_at_companion_us: Option<u64>,
        mode: CompanionMode,
        cancel_arm: bool,
    ) -> bool {
        if !mode_is_finite(&mode) || source_companion_us > now_us {
            return false;
        }
        if expires_at_companion_us.is_some_and(|exp| now_us >= exp) {
            return false;
        }
        let revision = self.next_cmd_revision.fetch_add(1, Ordering::Relaxed);
        let staged = StagedCommand {
            revision,
            staged_at_companion_us: now_us,
            source_companion_us,
            boot_session_epoch,
            expires_at_companion_us,
            mode,
        };
        if cancel_arm {
            // A superseding stop immediately cancels any queued or in-flight Arm write.
            self.cancel_pending_arm();
        }
        if matches!(mode, CompanionMode::Disarmed) {
            self.core
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .record_local_disarm_stop();
        } else if cancel_arm
            && matches!(
                mode,
                CompanionMode::BellyFlopPerch | CompanionMode::HoldPosition
            )
        {
            self.core
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .record_local_posture_stop();
        }
        let _ = self.mode_tx.send(Some(staged));
        true
    }

    /// Immediately cancels any queued or currently blocked [`ArmRequestIntent`] write without
    /// altering link health or triggering a serial purge.
    pub fn cancel_pending_arm(&self) {
        *self
            .pending_arm
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = None;
        self.core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .cancel_arm_requests();
        self.purge_tx.send_modify(|v| *v = v.wrapping_add(1));
    }

    /// Clears the staged [`CompanionMode`] slot without cancelling any pending or blocked
    /// [`ArmRequestIntent`] write, waking any blocked command write so superseded frames abort
    /// immediately (`R2-A`).
    pub fn clear_staged_command_preserving_arm(&self) {
        let _ = self.mode_tx.send(None);
    }

    /// Clears any staged [`CompanionMode`] and cancels any pending or blocked Arm write while
    /// keeping `40 Hz` `Ping` `ClockSync` active.
    pub fn clear_command_mode(&self) {
        self.cancel_pending_arm();
        let _ = self.mode_tx.send(None);
    }

    /// Submits one one-shot Wire v7 [`ArmRequestFrame`] intent captured at the current monotonic
    /// timestamp and `clock_lock_epoch`.
    ///
    /// Returns `false` and discards the intent immediately when no fresh `ClockSync`-accepted
    /// `Pong` evidence or live MCU `Hello` exists at submission; a queued intent is also discarded
    /// without retry if the submitting `clock_lock_epoch` is lost or it ages past `200 ms`.
    pub fn request_network_arm(&self) -> bool {
        self.submit_arm_request(None, None)
    }

    /// Submits one one-shot Wire v7 [`ArmRequestFrame`] intent bound to `boot_session_epoch`.
    ///
    /// Returns `false` and discards immediately when `boot_session_epoch` does not match or no
    /// fresh accepted sync exists at submission; guarded TX also abandons the write on MCU reboot.
    pub fn request_network_arm_for_boot(&self, boot_session_epoch: u64) -> bool {
        self.submit_arm_request(Some(boot_session_epoch), None)
    }

    /// Submits one one-shot Wire v7 [`ArmRequestFrame`] intent bound to `boot_session_epoch` and
    /// carrying absolute companion expiry `expires_at_companion_us`; discarded at submission or
    /// trunk dispatch if `now_companion_us >= expires_at_companion_us` or boot changed.
    pub fn request_network_arm_for_boot_before(
        &self,
        boot_session_epoch: u64,
        expires_at_companion_us: u64,
    ) -> bool {
        self.submit_arm_request(Some(boot_session_epoch), Some(expires_at_companion_us))
    }

    fn submit_arm_request(
        &self,
        expected_boot_session_epoch: Option<u64>,
        expires_at_companion_us: Option<u64>,
    ) -> bool {
        let intent = {
            let mut guard = self
                .core
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let now_us = self.now_companion_us();
            if expected_boot_session_epoch
                .is_some_and(|expected| expected != guard.boot_session_epoch())
            {
                return false;
            }
            let Some(intent) = (match expires_at_companion_us {
                Some(exp) => guard.begin_arm_request_before(now_us, exp),
                None => guard.begin_arm_request(now_us),
            }) else {
                return false;
            };
            intent
        };
        *self
            .pending_arm
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(intent);
        self.arm_wake.notify_one();
        true
    }
}

/// Handle to the running companion trunk reader and writer tasks.
///
/// Dropping this handle automatically signals both background tasks to stop and release the
/// underlying serial stream; call [`Self::shutdown`] to also await task completion and inspect the
/// final [`TrunkHealthSnapshot`].
pub struct CompanionTrunkHandle {
    cmd: TrunkCommandHandle,
    bench_hold: bool,
    command_interval_us: u64,
    telemetry_rx: watch::Receiver<Option<McuTelemetry>>,
    health_tx: watch::Sender<TrunkHealthSnapshot>,
    health_rx: watch::Receiver<TrunkHealthSnapshot>,
    tap: Option<TrunkTap>,
    shutdown_guard: ShutdownOnDrop,
    reader_task: JoinHandle<()>,
    writer_task: JoinHandle<()>,
    power_task: Option<JoinHandle<()>>,
}

impl CompanionTrunkHandle {
    /// Returns a cloneable [`TrunkCommandHandle`] for concurrent observers and command producers
    /// (such as `bbnav trunk --mavlink-udp`) while this handle retains task/shutdown ownership.
    #[must_use]
    pub fn command_handle(&self) -> TrunkCommandHandle {
        self.cmd.clone()
    }

    /// Returns the current timestamp in this trunk's companion monotonic microsecond domain (the
    /// time origin expected by [`Self::set_command_mode_at`]).
    #[must_use]
    pub fn now_companion_us(&self) -> u64 {
        self.cmd.now_companion_us()
    }

    /// Converts a Tokio [`Instant`] captured at or after trunk creation into this trunk's
    /// companion monotonic microsecond domain, returning `None` if `instant` precedes trunk
    /// creation.
    #[must_use]
    pub fn companion_us_at(&self, instant: Instant) -> Option<u64> {
        self.cmd.companion_us_at(instant)
    }

    /// Atomically reads the trunk's current `boot_session_epoch`, newest telemetry frame (with its
    /// companion receive timestamp), and [`TrunkHealthSnapshot`] under one trunk lock.
    #[must_use]
    pub fn observe_state(&self) -> TrunkStateObservation {
        self.cmd.observe_state()
    }

    /// Stages one fresh [`CompanionMode`] producer update for transmission once
    /// `ClockSync::is_locked()`, stamping both `staged_at_companion_us` and `source_companion_us`
    /// at [`Self::now_companion_us`].
    ///
    /// Active producers (`HoldPosition`, `AutonomousVelocity`, `TeleopVelocity`) MUST call this
    /// (or [`Self::set_command_mode_at`]) periodically within `COMPANION_TIMEOUT_US` (`200 ms`);
    /// unrefreshed setpoints are never re-stamped or repeated indefinitely.
    ///
    /// Rejects non-finite (`NaN` / `Inf`) velocity setpoints at the companion boundary and returns
    /// `false` without overwriting the previous valid setpoint.
    pub fn set_command_mode(&self, mode: CompanionMode) -> bool {
        let now_us = self.now_companion_us();
        self.cmd.stage_command(now_us, now_us, None, mode)
    }

    /// Stages one fresh [`CompanionMode`] producer update with an explicit trunk-domain packet
    /// origin timestamp `source_companion_us` (obtained from [`Self::now_companion_us`] or
    /// [`Self::companion_us_at`] when a relay received the operator packet).
    ///
    /// Calling this method records that the local producer/relay task is alive at
    /// [`Self::now_companion_us`] while carrying relative `source_age_us` on the wire so
    /// [`bbcore::CommandMux`] enforces the `300 ms` teleop zero-velocity deadman during RF stick
    /// silence.
    ///
    /// Rejects non-finite (`NaN` / `Inf`) setpoints and future timestamps
    /// (`source_companion_us > self.now_companion_us()`), returning `false` without overwriting
    /// the previous valid setpoint.
    pub fn set_command_mode_at(&self, source_companion_us: u64, mode: CompanionMode) -> bool {
        self.cmd.set_command_mode_at(source_companion_us, mode)
    }

    /// Stages one fresh [`CompanionMode`] update bound to `boot_session_epoch`.
    pub fn set_command_mode_for_boot(
        &self,
        boot_session_epoch: u64,
        source_companion_us: u64,
        mode: CompanionMode,
    ) -> bool {
        self.cmd
            .set_command_mode_for_boot(boot_session_epoch, source_companion_us, mode)
    }

    /// Clears any staged [`CompanionMode`] so zero `CompanionCommand` frames are emitted while
    /// keeping `40 Hz` `Ping` `ClockSync` traffic active.
    pub fn clear_command_mode(&self) {
        self.cmd.clear_command_mode();
    }

    /// Submits one one-shot Wire v7 [`ArmRequestFrame`] intent; see
    /// [`TrunkCommandHandle::request_network_arm`].
    pub fn request_network_arm(&self) -> bool {
        self.cmd.request_network_arm()
    }

    /// Submits one one-shot Wire v7 [`ArmRequestFrame`] intent bound to `boot_session_epoch`; see
    /// [`TrunkCommandHandle::request_network_arm_for_boot`].
    pub fn request_network_arm_for_boot(&self, boot_session_epoch: u64) -> bool {
        self.cmd.request_network_arm_for_boot(boot_session_epoch)
    }

    /// Submits one one-shot Wire v7 [`ArmRequestFrame`] intent bound to `boot_session_epoch` and
    /// absolute companion expiry `expires_at_companion_us`.
    pub fn request_network_arm_for_boot_before(
        &self,
        boot_session_epoch: u64,
        expires_at_companion_us: u64,
    ) -> bool {
        self.cmd
            .request_network_arm_for_boot_before(boot_session_epoch, expires_at_companion_us)
    }

    /// Subscribes to decoded `250 Hz` [`McuTelemetry`] frames.
    #[must_use]
    pub fn telemetry_receiver(&self) -> watch::Receiver<Option<McuTelemetry>> {
        self.telemetry_rx.clone()
    }

    /// Returns a receiver on the opt-in [`TrunkTapEvent`] tap, or `None` when the trunk was spawned
    /// with `tap_capacity: None`. The first call gets every event since spawn; later calls see
    /// events from the moment they subscribe.
    #[must_use]
    pub fn tap_receiver(&self) -> Option<broadcast::Receiver<TrunkTapEvent>> {
        let tap = self.tap.as_ref()?;
        let first = tap
            .first_rx
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .take();
        Some(first.unwrap_or_else(|| tap.tx.subscribe()))
    }

    /// Subscribes to [`TrunkHealthSnapshot`] updates.
    #[must_use]
    pub fn health_receiver(&self) -> watch::Receiver<TrunkHealthSnapshot> {
        self.health_rx.clone()
    }

    /// Returns the most recently published [`McuTelemetry`] frame, if any.
    #[must_use]
    pub fn latest_telemetry(&self) -> Option<McuTelemetry> {
        *self.telemetry_rx.borrow()
    }

    /// Returns the most recently decoded [`JointTelemetry`] frame for the current MCU boot
    /// session, if any.
    #[must_use]
    pub fn latest_joint_telemetry(&self) -> Option<JointTelemetry> {
        self.cmd
            .core
            .lock()
            .expect("trunk core mutex")
            .latest_joint_telemetry()
    }

    /// Returns the most recently published [`TrunkHealthSnapshot`], refreshed with the latest
    /// companion-side [`PowerTelemetry`] source value so a failed power poll is never masked by a
    /// stale trunk-health cache.
    #[must_use]
    pub fn latest_health(&self) -> TrunkHealthSnapshot {
        let mut snap = *self.health_rx.borrow();
        snap.power = self
            .cmd
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .current_power();
        snap
    }

    /// Returns `true` when this trunk handle was configured with `--bench-hold` (`50 Hz`
    /// [`CompanionMode::HoldPosition`] staging in [`drive_trunk_until_exit`]).
    #[must_use]
    pub const fn bench_hold(&self) -> bool {
        self.bench_hold
    }

    /// Signals both reader and writer tasks to stop, awaits their completion, and returns the
    /// final [`TrunkHealthSnapshot`].
    pub async fn shutdown(self) -> TrunkHealthSnapshot {
        let Self {
            cmd,
            bench_hold: _,
            command_interval_us: _,
            telemetry_rx: _,
            health_tx,
            health_rx,
            tap: _,
            shutdown_guard,
            reader_task,
            writer_task,
            power_task,
        } = self;
        drop(shutdown_guard);
        let _ = reader_task.await;
        let _ = writer_task.await;
        // Preserve the last published serial health right after both serial tasks stop so waiting
        // for any in-flight blocking power poll cannot age serial link metrics past
        // `stale_timeout_us`.
        let mut snapshot = *health_rx.borrow();
        if let Some(task) = power_task {
            let _ = task.await;
        }
        snapshot.power = cmd
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .current_power();
        let _ = health_tx.send(snapshot);
        snapshot
    }
}

#[inline]
fn elapsed_us(boot: Instant) -> u64 {
    u64::try_from(boot.elapsed().as_micros()).unwrap_or(u64::MAX)
}

/// Spawns split async COBS reader and scheduled `Ping` + `CompanionCommand` writer tasks over any
/// full-duplex `AsyncRead` + `AsyncWrite` byte stream (`tokio_serial::SerialStream` or
/// `tokio::io::DuplexStream`).
pub fn spawn_companion_trunk_io<R, W>(
    reader: R,
    writer: W,
    cfg: TrunkConfig,
) -> Result<CompanionTrunkHandle, TrunkError>
where
    R: AsyncRead + Unpin + Send + 'static,
    W: AsyncWrite + Unpin + Send + 'static,
{
    spawn_companion_trunk_io_with_tx_discard(reader, writer, cfg, || Ok(()))
}

#[cfg(test)]
type TestPowerPollerFactory =
    Box<dyn FnOnce(watch::Receiver<bool>) -> (watch::Receiver<PowerTelemetry>, JoinHandle<()>)>;

enum TrunkPowerInput {
    Fixed(PowerTelemetry),
    HostPoller,
    #[cfg(test)]
    Watch(watch::Receiver<PowerTelemetry>),
    #[cfg(test)]
    CustomPoller(TestPowerPollerFactory),
}

pub fn spawn_companion_trunk_io_with_power<R, W>(
    reader: R,
    writer: W,
    cfg: TrunkConfig,
    initial_power: PowerTelemetry,
) -> Result<CompanionTrunkHandle, TrunkError>
where
    R: AsyncRead + Unpin + Send + 'static,
    W: AsyncWrite + Unpin + Send + 'static,
{
    spawn_companion_trunk_io_internal(
        reader,
        writer,
        cfg,
        || Ok(()),
        TrunkPowerInput::Fixed(initial_power),
    )
}

#[cfg(test)]
fn spawn_companion_trunk_io_with_power_watch_and_tx_discard<R, W, F>(
    reader: R,
    writer: W,
    cfg: TrunkConfig,
    on_tx_discard: F,
    power_rx: watch::Receiver<PowerTelemetry>,
) -> Result<CompanionTrunkHandle, TrunkError>
where
    R: AsyncRead + Unpin + Send + 'static,
    W: AsyncWrite + Unpin + Send + 'static,
    F: FnMut() -> std::io::Result<()> + Send + 'static,
{
    spawn_companion_trunk_io_internal(
        reader,
        writer,
        cfg,
        on_tx_discard,
        TrunkPowerInput::Watch(power_rx),
    )
}

#[cfg(test)]
fn spawn_companion_trunk_io_with_power_poller<R, W, P>(
    reader: R,
    writer: W,
    cfg: TrunkConfig,
    spawn_poller: P,
) -> Result<CompanionTrunkHandle, TrunkError>
where
    R: AsyncRead + Unpin + Send + 'static,
    W: AsyncWrite + Unpin + Send + 'static,
    P: FnOnce(watch::Receiver<bool>) -> (watch::Receiver<PowerTelemetry>, JoinHandle<()>) + 'static,
{
    spawn_companion_trunk_io_internal(
        reader,
        writer,
        cfg,
        || Ok(()),
        TrunkPowerInput::CustomPoller(Box::new(spawn_poller)),
    )
}

/// Spawns split async COBS reader and scheduled `Ping` + `CompanionCommand` writer tasks with an
/// `on_tx_discard` callback invoked whenever the link crosses `stale_timeout_us` (latched across
/// short reconnects between writer ticks while `!transport_closed`) or encounters a bounded TX
/// write timeout, allowing OS serial streams to flush queued kernel output bytes
/// (`ClearBuffer::Output`) alongside prepending the `COBS_ABORT_RESYNC` overflow padding (`256`
/// bytes of `0xFF`, then `0x00`) before the next frame. If `on_tx_discard` returns `Err(_)`, the
/// writer marks `transport_closed` and
/// stops immediately so unpurged pre-blackout bytes cannot be followed by fresh frames.
pub fn spawn_companion_trunk_io_with_tx_discard<R, W, F>(
    reader: R,
    writer: W,
    cfg: TrunkConfig,
    on_tx_discard: F,
) -> Result<CompanionTrunkHandle, TrunkError>
where
    R: AsyncRead + Unpin + Send + 'static,
    W: AsyncWrite + Unpin + Send + 'static,
    F: FnMut() -> std::io::Result<()> + Send + 'static,
{
    spawn_companion_trunk_io_internal(
        reader,
        writer,
        cfg,
        on_tx_discard,
        TrunkPowerInput::Fixed(PowerTelemetry::Unavailable),
    )
}

fn spawn_companion_trunk_io_internal<R, W, F>(
    mut reader: R,
    mut writer: W,
    cfg: TrunkConfig,
    mut on_tx_discard: F,
    power_input: TrunkPowerInput,
) -> Result<CompanionTrunkHandle, TrunkError>
where
    R: AsyncRead + Unpin + Send + 'static,
    W: AsyncWrite + Unpin + Send + 'static,
    F: FnMut() -> std::io::Result<()> + Send + 'static,
{
    cfg.validate().map_err(TrunkError::InvalidConfig)?;

    let boot = Instant::now();
    let bench_hold = cfg.bench_hold;
    let command_interval_us = cfg.command_interval_us;
    let (shutdown_tx, shutdown_rx) = watch::channel(false);
    let (power_source, power_task) = match power_input {
        TrunkPowerInput::Fixed(power) => (PowerSource::Fixed(power), None),
        TrunkPowerInput::HostPoller => {
            let (rx, task) = crate::power::spawn_host_power_poller(
                crate::power::DEFAULT_POWER_I2C_DEV,
                crate::power::DEFAULT_POWER_POLL_INTERVAL_US,
                shutdown_rx.clone(),
            );
            (PowerSource::Watch(rx), Some(task))
        }
        #[cfg(test)]
        TrunkPowerInput::Watch(rx) => (PowerSource::Watch(rx), None),
        #[cfg(test)]
        TrunkPowerInput::CustomPoller(spawn_poller) => {
            let (rx, task) = spawn_poller(shutdown_rx.clone());
            (PowerSource::Watch(rx), Some(task))
        }
    };
    let mut initial_core = CompanionTrunkCore::with_session_nonce(
        cfg.stale_timeout_us,
        cfg.max_rtt_us,
        cfg.max_slew_us,
        next_companion_session_nonce(),
    );
    initial_core.set_power_source(power_source);
    let core = Arc::new(Mutex::new(initial_core));
    let initial_health = core
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
        .snapshot(0);
    let tap = cfg.tap_capacity.map(|capacity| {
        let (tx, first_rx) = broadcast::channel(capacity);
        core.lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .set_tap(tx.clone());
        TrunkTap {
            tx,
            first_rx: Mutex::new(Some(first_rx)),
        }
    });

    let (mode_tx, mode_rx) = watch::channel::<Option<StagedCommand>>(None);
    let pending_arm: Arc<Mutex<Option<ArmRequestIntent>>> = Arc::new(Mutex::new(None));
    let arm_wake = Arc::new(Notify::new());
    let (telemetry_tx, telemetry_rx) = watch::channel(None);
    let (health_tx, health_rx) = watch::channel(initial_health);
    let handle_health_tx = health_tx.clone();
    let (purge_tx, purge_rx) = watch::channel(0u64);
    let handle_purge_tx = purge_tx.clone();
    let cmd_wake = Arc::new(Notify::new());

    let reader_core = Arc::clone(&core);
    let reader_health_tx = health_tx.clone();
    let reader_stop_tx = shutdown_tx.clone();
    let reader_cmd_wake = Arc::clone(&cmd_wake);
    let mut reader_shutdown = shutdown_rx.clone();
    let reader_task = tokio::spawn(async move {
        let mut rx_buf = [0u8; 512];
        loop {
            if *reader_shutdown.borrow_and_update() {
                break;
            }
            tokio::select! {
                biased;
                res = reader_shutdown.changed() => {
                    if res.is_err() || *reader_shutdown.borrow_and_update() {
                        break;
                    }
                }
                read_res = reader.read(&mut rx_buf) => {
                    let now_us = elapsed_us(boot);
                    match read_res {
                        Err(err) if err.kind() == std::io::ErrorKind::Interrupted => {}
                        Ok(0) | Err(_) => {
                            {
                                let mut guard = reader_core
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                                guard.note_stream_closed();
                                // The terminal snapshot reaches the tap before shutdown is
                                // signalled, stamped under the lock it is published under.
                                let closed_us = elapsed_us(boot);
                                let snapshot = guard.snapshot(closed_us);
                                guard.publish_tap_health(closed_us, snapshot);
                                let _ = reader_health_tx.send(snapshot);
                            }
                            let _ = reader_stop_tx.send(true);
                            break;
                        }
                        Ok(n) => {
                            let (maybe_telem, boot_changed, wake_cmd, notify_guard) = {
                                let mut guard = reader_core
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                                let prev_epoch = guard.clock_lock_epoch();
                                let prev_peer_nonce = guard.peer_hello().map(|h| h.session_nonce);
                                let prev_boot_epoch = guard.boot_session_epoch();
                                let prev_purge_epoch = guard.stale_purge_epoch();
                                let telem = guard.ingest_rx_bytes(now_us, &rx_buf[..n]);
                                let next_purge_epoch = guard.stale_purge_epoch();
                                let boot_changed = guard.boot_session_epoch() != prev_boot_epoch;
                                let lock_changed = guard.clock_lock_epoch() != prev_epoch;
                                let notify_guard = guard.has_pending_stale_tx_purge()
                                    || next_purge_epoch != prev_purge_epoch
                                    || boot_changed
                                    || lock_changed;
                                let wake_cmd = lock_changed
                                    || (guard.peer_hello().map(|h| h.session_nonce)
                                        != prev_peer_nonce
                                        && guard.peer_hello().is_some());
                                (telem, boot_changed, wake_cmd, notify_guard)
                            };
                            if notify_guard {
                                purge_tx.send_modify(|v| *v = v.wrapping_add(1));
                            }
                            if wake_cmd {
                                reader_cmd_wake.notify_one();
                            }
                            if let Some(telem) = maybe_telem {
                                let _ = telemetry_tx.send(Some(telem));
                            } else if boot_changed {
                                let _ = telemetry_tx.send(None);
                            }
                            {
                                let guard = reader_core
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                                let _ = reader_health_tx.send(guard.snapshot(elapsed_us(boot)));
                            }
                        }
                    }
                }
            }
        }
    });

    let handle_core = Arc::clone(&core);
    let writer_core = Arc::clone(&core);
    let writer_stop_tx = shutdown_tx.clone();
    let mut writer_shutdown = shutdown_rx;
    let mut writer_purge_rx = purge_rx;
    let mut writer_mode_rx = mode_rx;
    let writer_cmd_wake = cmd_wake;
    let writer_pending_arm = Arc::clone(&pending_arm);
    let writer_arm_wake = Arc::clone(&arm_wake);
    let write_timeout = Duration::from_micros(cfg.write_timeout_us);
    let ping_period = Duration::from_micros(cfg.ping_interval_us);
    let cmd_period = Duration::from_micros(cfg.command_interval_us);
    let hello_period = Duration::from_micros(DEFAULT_HELLO_INTERVAL_US);

    let writer_task = tokio::spawn(async move {
        let mut ping_ticker = tokio::time::interval(ping_period);
        ping_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
        let mut cmd_ticker = tokio::time::interval(cmd_period);
        cmd_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
        let mut hello_ticker = tokio::time::interval_at(boot + hello_period, hello_period);
        hello_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut need_resync_delimiter = false;
        let mut last_delivered_cmd: Option<(u64, u64)> = None;

        loop {
            if *writer_shutdown.borrow_and_update() {
                break;
            }
            let mut send_ping = false;
            let mut send_hello = false;
            let mut send_cmd = false;
            let mut send_arm = false;

            tokio::select! {
                biased;
                res = writer_shutdown.changed() => {
                    if res.is_err() || *writer_shutdown.borrow_and_update() {
                        break;
                    }
                }
                Ok(()) = writer_purge_rx.changed() => {}
                _ = ping_ticker.tick() => {
                    send_ping = true;
                }
                _ = hello_ticker.tick() => {
                    send_hello = true;
                }
                res = writer_mode_rx.changed() => {
                    if res.is_ok() {
                        send_cmd = true;
                    }
                }
                _ = writer_arm_wake.notified() => {
                    send_arm = true;
                }
                _ = writer_cmd_wake.notified() => {
                    send_cmd = true;
                }
                _ = cmd_ticker.tick() => {
                    send_cmd = true;
                }
            }

            if !drain_pending_stale_purge(
                boot,
                &writer_core,
                &health_tx,
                &writer_stop_tx,
                &mut need_resync_delimiter,
                &mut on_tx_discard,
            ) {
                break;
            }

            if send_ping {
                let encoded = {
                    let mut guard = writer_core
                        .lock()
                        .unwrap_or_else(std::sync::PoisonError::into_inner);
                    let now_us = elapsed_us(boot);
                    guard
                        .encode_ping(now_us, &mut wire_buf)
                        .ok()
                        .map(|slice| (slice.len(), now_us))
                };
                if let Some((len, now_us)) = encoded {
                    let outcome = write_frame_bounded(
                        &mut writer,
                        &wire_buf[..len],
                        write_timeout,
                        boot,
                        &writer_core,
                        &mut writer_purge_rx,
                        &mut writer_shutdown,
                        &mut need_resync_delimiter,
                        None,
                    )
                    .await;
                    match outcome {
                        WriteOutcome::Delivered => {
                            let mut guard = writer_core
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner);
                            guard.note_ping_sent();
                            if guard.is_hello_due(now_us) {
                                send_hello = true;
                            }
                        }
                        WriteOutcome::StalePurge => {
                            writer_core
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner)
                                .abort_last_ping();
                            if !drain_pending_stale_purge(
                                boot,
                                &writer_core,
                                &health_tx,
                                &writer_stop_tx,
                                &mut need_resync_delimiter,
                                &mut on_tx_discard,
                            ) {
                                break;
                            }
                        }
                        WriteOutcome::BootEpochMismatch
                        | WriteOutcome::ArmGuardInvalidated
                        | WriteOutcome::CommandExpired
                        | WriteOutcome::CommandSuperseded => {}
                        WriteOutcome::TimedOut => {
                            {
                                let mut guard = writer_core
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                                guard.abort_last_ping();
                                guard.note_tx_write_timeout();
                            }
                            if on_tx_discard().is_err() {
                                fail_writer_transport(
                                    boot,
                                    &writer_core,
                                    &health_tx,
                                    &writer_stop_tx,
                                );
                                break;
                            }
                        }
                        WriteOutcome::FatalIo => {
                            writer_core
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner)
                                .abort_last_ping();
                            fail_writer_transport(boot, &writer_core, &health_tx, &writer_stop_tx);
                            break;
                        }
                        WriteOutcome::Shutdown => {
                            writer_core
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner)
                                .abort_last_ping();
                            break;
                        }
                    }
                }
            }

            if send_hello {
                let now_us = elapsed_us(boot);
                let encoded_len = {
                    let mut guard = writer_core
                        .lock()
                        .unwrap_or_else(std::sync::PoisonError::into_inner);
                    if guard.is_hello_due(now_us) {
                        guard
                            .encode_hello(now_us, &mut wire_buf)
                            .ok()
                            .map(<[u8]>::len)
                    } else {
                        None
                    }
                };
                if let Some(len) = encoded_len {
                    let outcome = write_frame_bounded(
                        &mut writer,
                        &wire_buf[..len],
                        write_timeout,
                        boot,
                        &writer_core,
                        &mut writer_purge_rx,
                        &mut writer_shutdown,
                        &mut need_resync_delimiter,
                        None,
                    )
                    .await;
                    match outcome {
                        WriteOutcome::Delivered => {
                            writer_core
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner)
                                .note_hello_sent(now_us);
                        }
                        WriteOutcome::StalePurge => {
                            if !drain_pending_stale_purge(
                                boot,
                                &writer_core,
                                &health_tx,
                                &writer_stop_tx,
                                &mut need_resync_delimiter,
                                &mut on_tx_discard,
                            ) {
                                break;
                            }
                        }
                        WriteOutcome::BootEpochMismatch
                        | WriteOutcome::ArmGuardInvalidated
                        | WriteOutcome::CommandExpired
                        | WriteOutcome::CommandSuperseded => {}
                        WriteOutcome::TimedOut => {
                            writer_core
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner)
                                .note_tx_write_timeout();
                            if on_tx_discard().is_err() {
                                fail_writer_transport(
                                    boot,
                                    &writer_core,
                                    &health_tx,
                                    &writer_stop_tx,
                                );
                                break;
                            }
                        }
                        WriteOutcome::FatalIo => {
                            fail_writer_transport(boot, &writer_core, &health_tx, &writer_stop_tx);
                            break;
                        }
                        WriteOutcome::Shutdown => break,
                    }
                }
            }

            if send_cmd {
                let staged = *writer_mode_rx.borrow_and_update();
                match staged {
                    None => {
                        last_delivered_cmd = None;
                    }
                    Some(staged_cmd) => {
                        let encoded = {
                            let mut guard = writer_core
                                .lock()
                                .unwrap_or_else(std::sync::PoisonError::into_inner);
                            let now_us = elapsed_us(boot);
                            let lock_epoch = guard.clock_lock_epoch();
                            if staged_cmd
                                .boot_session_epoch
                                .is_some_and(|expected| expected != guard.boot_session_epoch())
                                || staged_cmd
                                    .expires_at_companion_us
                                    .is_some_and(|exp| now_us >= exp)
                                || last_delivered_cmd == Some((staged_cmd.revision, lock_epoch))
                            {
                                None
                            } else {
                                guard
                                    .encode_command_staged(
                                        now_us,
                                        staged_cmd.staged_at_companion_us,
                                        staged_cmd.source_companion_us,
                                        staged_cmd.mode,
                                        &mut wire_buf,
                                    )
                                    .ok()
                                    .flatten()
                                    .map(|slice| (slice.len(), lock_epoch))
                            }
                        };
                        if let Some((len, lock_epoch)) = encoded {
                            let mut guard_mode_rx = writer_mode_rx.clone();
                            let outcome = write_frame_bounded_inner(
                                &mut writer,
                                &wire_buf[..len],
                                write_timeout,
                                boot,
                                &writer_core,
                                &mut writer_purge_rx,
                                &mut writer_shutdown,
                                &mut need_resync_delimiter,
                                staged_cmd.boot_session_epoch,
                                None,
                                staged_cmd.expires_at_companion_us,
                                Some((&mut guard_mode_rx, staged_cmd.mode)),
                            )
                            .await;
                            match outcome {
                                WriteOutcome::Delivered => {
                                    last_delivered_cmd = Some((staged_cmd.revision, lock_epoch));
                                    let mut guard = writer_core
                                        .lock()
                                        .unwrap_or_else(std::sync::PoisonError::into_inner);
                                    let sent_us = elapsed_us(boot);
                                    guard.note_command_sent(sent_us);
                                }
                                WriteOutcome::BootEpochMismatch
                                | WriteOutcome::ArmGuardInvalidated
                                | WriteOutcome::CommandExpired
                                | WriteOutcome::CommandSuperseded => {}
                                WriteOutcome::StalePurge => {
                                    if !drain_pending_stale_purge(
                                        boot,
                                        &writer_core,
                                        &health_tx,
                                        &writer_stop_tx,
                                        &mut need_resync_delimiter,
                                        &mut on_tx_discard,
                                    ) {
                                        break;
                                    }
                                }
                                WriteOutcome::TimedOut => {
                                    writer_core
                                        .lock()
                                        .unwrap_or_else(std::sync::PoisonError::into_inner)
                                        .note_tx_write_timeout();
                                    if on_tx_discard().is_err() {
                                        fail_writer_transport(
                                            boot,
                                            &writer_core,
                                            &health_tx,
                                            &writer_stop_tx,
                                        );
                                        break;
                                    }
                                }
                                WriteOutcome::FatalIo => {
                                    fail_writer_transport(
                                        boot,
                                        &writer_core,
                                        &health_tx,
                                        &writer_stop_tx,
                                    );
                                    break;
                                }
                                WriteOutcome::Shutdown => break,
                            }
                        }
                    }
                }
            }

            if send_arm {
                let pending = writer_pending_arm
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .take();
                if let Some(intent) = pending {
                    let write_guard = intent.write_guard();
                    let encoded_len = {
                        let mut guard = writer_core
                            .lock()
                            .unwrap_or_else(std::sync::PoisonError::into_inner);
                        let now_us = elapsed_us(boot);
                        guard
                            .encode_arm_request(now_us, intent, &mut wire_buf)
                            .ok()
                            .flatten()
                            .map(<[u8]>::len)
                    };
                    if let Some(len) = encoded_len {
                        let outcome = write_frame_bounded_guarded(
                            &mut writer,
                            &wire_buf[..len],
                            write_timeout,
                            boot,
                            &writer_core,
                            &mut writer_purge_rx,
                            &mut writer_shutdown,
                            &mut need_resync_delimiter,
                            Some(write_guard.boot_session_epoch),
                            Some(write_guard),
                        )
                        .await;
                        match outcome {
                            WriteOutcome::Delivered => {
                                writer_core
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                                    .note_arm_request_sent();
                            }
                            WriteOutcome::BootEpochMismatch
                            | WriteOutcome::ArmGuardInvalidated
                            | WriteOutcome::CommandExpired
                            | WriteOutcome::CommandSuperseded => {}
                            WriteOutcome::StalePurge => {
                                if !drain_pending_stale_purge(
                                    boot,
                                    &writer_core,
                                    &health_tx,
                                    &writer_stop_tx,
                                    &mut need_resync_delimiter,
                                    &mut on_tx_discard,
                                ) {
                                    break;
                                }
                            }
                            WriteOutcome::TimedOut => {
                                writer_core
                                    .lock()
                                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                                    .note_tx_write_timeout();
                                if on_tx_discard().is_err() {
                                    fail_writer_transport(
                                        boot,
                                        &writer_core,
                                        &health_tx,
                                        &writer_stop_tx,
                                    );
                                    break;
                                }
                            }
                            WriteOutcome::FatalIo => {
                                fail_writer_transport(
                                    boot,
                                    &writer_core,
                                    &health_tx,
                                    &writer_stop_tx,
                                );
                                break;
                            }
                            WriteOutcome::Shutdown => break,
                        }
                    }
                }
            }

            {
                let mut guard = writer_core
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                // Sampled under the lock so a concurrent reader-EOF publication cannot land
                // between this stamp and its publication.
                let now_post_us = elapsed_us(boot);
                let snapshot = guard.snapshot(now_post_us);
                guard.publish_tap_health(now_post_us, snapshot);
                let _ = health_tx.send(snapshot);
            }
        }
    });

    Ok(CompanionTrunkHandle {
        cmd: TrunkCommandHandle {
            boot,
            core: handle_core,
            next_cmd_revision: Arc::new(AtomicU64::new(1)),
            mode_tx,
            pending_arm,
            arm_wake,
            purge_tx: handle_purge_tx,
            has_tap: tap.is_some(),
        },
        bench_hold,
        command_interval_us,
        telemetry_rx,
        health_tx: handle_health_tx,
        health_rx,
        tap,
        shutdown_guard: ShutdownOnDrop(shutdown_tx),
        reader_task,
        writer_task,
        power_task,
    })
}

fn fail_writer_transport(
    boot: Instant,
    core: &Mutex<CompanionTrunkCore>,
    health_tx: &watch::Sender<TrunkHealthSnapshot>,
    stop_tx: &watch::Sender<bool>,
) {
    {
        let mut guard = core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let now_err_us = elapsed_us(boot);
        guard.note_stream_closed();
        // The terminal snapshot reaches the tap before shutdown is signalled.
        let snapshot = guard.snapshot(now_err_us);
        guard.publish_tap_health(now_err_us, snapshot);
        let _ = health_tx.send(snapshot);
    }
    let _ = stop_tx.send(true);
}

fn drain_pending_stale_purge<F>(
    boot: Instant,
    core: &Mutex<CompanionTrunkCore>,
    health_tx: &watch::Sender<TrunkHealthSnapshot>,
    stop_tx: &watch::Sender<bool>,
    need_resync_delimiter: &mut bool,
    on_tx_discard: &mut F,
) -> bool
where
    F: FnMut() -> std::io::Result<()>,
{
    let now_purge_us = elapsed_us(boot);
    let should_purge = {
        let mut guard = core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        guard.expire_if_stale(now_purge_us);
        guard.take_pending_stale_tx_purge()
    };
    if should_purge {
        if on_tx_discard().is_err() {
            fail_writer_transport(boot, core, health_tx, stop_tx);
            return false;
        }
        *need_resync_delimiter = true;
    }
    true
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WriteOutcome {
    Delivered,
    StalePurge,
    BootEpochMismatch,
    ArmGuardInvalidated,
    CommandExpired,
    CommandSuperseded,
    TimedOut,
    FatalIo,
    Shutdown,
}

/// Nonblocking write guard serialized with [`CompanionTrunkCore`] invalidation under `core.lock()`.
///
/// Transport boundary: bytes already accepted by the underlying OS transport buffer before reboot
/// detection cannot be recalled by an epoch check; any remaining bytes not yet handed to the inner
/// writer are abandoned on epoch, arm-guard, command-expiry, or staging-mode supersession (`R2-A`),
/// and any aborted partial write requests bounded COBS overflow padding (`COBS_ABORT_RESYNC`) before
/// the next frame so an in-flight COBS body cannot be completed by a bare `0x00` delimiter while
/// keeping the trunk running.
struct PurgeGuardedWriter<'a, W> {
    inner: &'a mut W,
    boot: Instant,
    core: &'a Mutex<CompanionTrunkCore>,
    expected_boot_epoch: Option<u64>,
    arm_guard: Option<ArmWriteGuard>,
    cmd_deadline_us: Option<u64>,
    staged_mode_guard: Option<(watch::Receiver<Option<StagedCommand>>, CompanionMode)>,
    aborted_for_stale_purge: bool,
    aborted_for_boot_epoch: bool,
    aborted_for_arm_guard: bool,
    aborted_for_cmd_expired: bool,
    aborted_for_mode_superseded: bool,
    wrote_any_bytes: bool,
}

impl<W: AsyncWrite + Unpin> AsyncWrite for PurgeGuardedWriter<'_, W> {
    fn poll_write(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<std::io::Result<usize>> {
        let this = self.get_mut();
        let mut guard = this
            .core
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        // Sample companion time AFTER acquiring `core.lock()` so lock contention at expiry can
        // never let an expired ArmRequest or deadline-bounded command pass the write guard.
        let now_us = elapsed_us(this.boot);
        guard.expire_if_stale(now_us);
        if guard.has_pending_stale_tx_purge() {
            drop(guard);
            this.aborted_for_stale_purge = true;
            return Poll::Ready(Err(std::io::Error::other("stale tx purge due")));
        }
        if this
            .expected_boot_epoch
            .is_some_and(|expected| expected != guard.boot_session_epoch())
        {
            drop(guard);
            this.aborted_for_boot_epoch = true;
            return Poll::Ready(Err(std::io::Error::other("boot session epoch changed")));
        }
        if let Some(arm_guard) = this.arm_guard
            && !guard.is_arm_write_guard_valid(now_us, arm_guard)
        {
            drop(guard);
            this.aborted_for_arm_guard = true;
            return Poll::Ready(Err(std::io::Error::other("arm request guard invalidated")));
        }
        if this.cmd_deadline_us.is_some_and(|exp| now_us >= exp) {
            drop(guard);
            this.aborted_for_cmd_expired = true;
            return Poll::Ready(Err(std::io::Error::other(
                "staged command deadline expired",
            )));
        }
        // Keep both `core` and the `mode_tx` watch read guard alive across the synchronous
        // nonblocking `poll_write` (released before returning `Poll`, never held across an
        // `.await`) so a concurrent reader boot/lock invalidation or `mode_tx.send(...)` staging
        // clear/replacement cannot complete between the guard check and submitting bytes to the
        // transport. Lock order is strictly `core` -> `mode_rx` watch -> `inner` (`mode_tx.send`
        // and `inner` never acquire `core` or each other).
        let mode_guard = if let Some((mode_rx, expected_mode)) = &this.staged_mode_guard {
            let borrowed = mode_rx.borrow();
            if borrowed.map(|s| s.mode) != Some(*expected_mode) {
                drop(borrowed);
                drop(guard);
                this.aborted_for_mode_superseded = true;
                return Poll::Ready(Err(std::io::Error::other("staged command mode superseded")));
            }
            Some(borrowed)
        } else {
            None
        };
        let poll = Pin::new(&mut *this.inner).poll_write(cx, buf);
        drop(mode_guard);
        drop(guard);
        if let Poll::Ready(Ok(n)) = poll
            && n > 0
        {
            this.wrote_any_bytes = true;
        }
        poll
    }

    fn poll_flush(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Pin::new(&mut *self.inner).poll_flush(cx)
    }

    fn poll_shutdown(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        Pin::new(&mut *self.inner).poll_shutdown(cx)
    }
}

#[allow(clippy::too_many_arguments)]
async fn write_frame_bounded<W: AsyncWrite + Unpin>(
    writer: &mut W,
    wire: &[u8],
    write_timeout: Duration,
    boot: Instant,
    core: &Mutex<CompanionTrunkCore>,
    purge_rx: &mut watch::Receiver<u64>,
    shutdown_rx: &mut watch::Receiver<bool>,
    need_resync_delimiter: &mut bool,
    expected_boot_epoch: Option<u64>,
) -> WriteOutcome {
    write_frame_bounded_guarded(
        writer,
        wire,
        write_timeout,
        boot,
        core,
        purge_rx,
        shutdown_rx,
        need_resync_delimiter,
        expected_boot_epoch,
        None,
    )
    .await
}

#[allow(clippy::too_many_arguments)]
async fn write_frame_bounded_guarded<W: AsyncWrite + Unpin>(
    writer: &mut W,
    wire: &[u8],
    write_timeout: Duration,
    boot: Instant,
    core: &Mutex<CompanionTrunkCore>,
    purge_rx: &mut watch::Receiver<u64>,
    shutdown_rx: &mut watch::Receiver<bool>,
    need_resync_delimiter: &mut bool,
    expected_boot_epoch: Option<u64>,
    arm_guard: Option<ArmWriteGuard>,
) -> WriteOutcome {
    write_frame_bounded_inner(
        writer,
        wire,
        write_timeout,
        boot,
        core,
        purge_rx,
        shutdown_rx,
        need_resync_delimiter,
        expected_boot_epoch,
        arm_guard,
        None,
        None,
    )
    .await
}

#[allow(clippy::too_many_arguments)]
async fn write_frame_bounded_inner<W: AsyncWrite + Unpin>(
    writer: &mut W,
    wire: &[u8],
    write_timeout: Duration,
    boot: Instant,
    core: &Mutex<CompanionTrunkCore>,
    purge_rx: &mut watch::Receiver<u64>,
    shutdown_rx: &mut watch::Receiver<bool>,
    need_resync_delimiter: &mut bool,
    expected_boot_epoch: Option<u64>,
    arm_guard: Option<ArmWriteGuard>,
    cmd_deadline_us: Option<u64>,
    mut staged_mode_guard: Option<(&mut watch::Receiver<Option<StagedCommand>>, CompanionMode)>,
) -> WriteOutcome {
    if *shutdown_rx.borrow_and_update() {
        return WriteOutcome::Shutdown;
    }
    let prepend_resync = *need_resync_delimiter;
    let writer_mode_guard = staged_mode_guard
        .as_ref()
        .map(|(rx, mode)| ((**rx).clone(), *mode));
    let mut guarded = PurgeGuardedWriter {
        inner: writer,
        boot,
        core,
        expected_boot_epoch,
        arm_guard,
        cmd_deadline_us,
        staged_mode_guard: writer_mode_guard,
        aborted_for_stale_purge: false,
        aborted_for_boot_epoch: false,
        aborted_for_arm_guard: false,
        aborted_for_cmd_expired: false,
        aborted_for_mode_superseded: false,
        wrote_any_bytes: false,
    };
    let stale_or_arm_guard = async {
        loop {
            let _ = *purge_rx.borrow_and_update();
            if let Some((mode_rx, expected_mode)) = staged_mode_guard.as_mut()
                && mode_rx.borrow_and_update().map(|s| s.mode) != Some(*expected_mode)
            {
                return WriteOutcome::CommandSuperseded;
            }
            let now_us = elapsed_us(boot);
            let next_deadline_us = {
                let mut guard = core
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                guard.expire_if_stale(now_us);
                if guard.has_pending_stale_tx_purge() {
                    return WriteOutcome::StalePurge;
                }
                if let Some(arm_guard) = arm_guard
                    && !guard.is_arm_write_guard_valid(now_us, arm_guard)
                {
                    return WriteOutcome::ArmGuardInvalidated;
                }
                if cmd_deadline_us.is_some_and(|exp| now_us >= exp) {
                    return WriteOutcome::CommandExpired;
                }
                let stale_dl = guard.next_stale_deadline_us();
                let arm_dl = arm_guard.and_then(|g| guard.arm_write_guard_deadline_us(g));
                [stale_dl, arm_dl, cmd_deadline_us]
                    .into_iter()
                    .flatten()
                    .min()
            };
            let wait_mode = async {
                match staged_mode_guard.as_mut() {
                    Some((mode_rx, _)) => {
                        if mode_rx.changed().await.is_err() {
                            std::future::pending::<()>().await;
                        }
                    }
                    None => std::future::pending::<()>().await,
                }
            };
            match next_deadline_us {
                Some(us) => {
                    tokio::select! {
                        Ok(()) = purge_rx.changed() => {}
                        () = wait_mode => {}
                        () = tokio::time::sleep_until(boot + Duration::from_micros(us)) => {}
                    }
                }
                None => {
                    tokio::select! {
                        res = purge_rx.changed() => {
                            if res.is_err() {
                                std::future::pending::<()>().await;
                            }
                        }
                        () = wait_mode => {}
                    }
                }
            }
        }
    };
    let outcome = {
        let send_fut = async {
            if prepend_resync {
                guarded.write_all(&COBS_ABORT_RESYNC).await?;
            }
            guarded.write_all(wire).await
        };
        tokio::select! {
            biased;
            _ = shutdown_rx.changed() => WriteOutcome::Shutdown,
            guard_outcome = stale_or_arm_guard => guard_outcome,
            res = tokio::time::timeout(write_timeout, send_fut) => {
                match res {
                    Ok(Ok(())) => WriteOutcome::Delivered,
                    Ok(Err(_)) if guarded.aborted_for_stale_purge => WriteOutcome::StalePurge,
                    Ok(Err(_)) if guarded.aborted_for_arm_guard => {
                        WriteOutcome::ArmGuardInvalidated
                    }
                    Ok(Err(_)) if guarded.aborted_for_cmd_expired => {
                        WriteOutcome::CommandExpired
                    }
                    Ok(Err(_)) if guarded.aborted_for_mode_superseded => {
                        WriteOutcome::CommandSuperseded
                    }
                    Ok(Err(_)) if guarded.aborted_for_boot_epoch => {
                        WriteOutcome::BootEpochMismatch
                    }
                    Ok(Err(err))
                        if matches!(
                            err.kind(),
                            std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                        ) =>
                    {
                        WriteOutcome::TimedOut
                    }
                    Ok(Err(_)) => WriteOutcome::FatalIo,
                    Err(_) => WriteOutcome::TimedOut,
                }
            }
        }
    };
    match outcome {
        WriteOutcome::Delivered => *need_resync_delimiter = false,
        WriteOutcome::TimedOut => *need_resync_delimiter = true,
        WriteOutcome::BootEpochMismatch
        | WriteOutcome::ArmGuardInvalidated
        | WriteOutcome::CommandExpired
        | WriteOutcome::CommandSuperseded
        | WriteOutcome::StalePurge
        | WriteOutcome::FatalIo
        | WriteOutcome::Shutdown => {
            if prepend_resync || guarded.wrote_any_bytes {
                *need_resync_delimiter = true;
            }
        }
    }
    outcome
}

struct SharedSerialHalf<T>(Arc<Mutex<T>>);

impl<T: AsyncRead + Unpin> AsyncRead for SharedSerialHalf<T> {
    fn poll_read(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<std::io::Result<()>> {
        let mut guard = self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        Pin::new(&mut *guard).poll_read(cx, buf)
    }
}

impl<T: AsyncWrite + Unpin> AsyncWrite for SharedSerialHalf<T> {
    fn poll_write(
        self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &[u8],
    ) -> Poll<std::io::Result<usize>> {
        let mut guard = self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        Pin::new(&mut *guard).poll_write(cx, buf)
    }

    fn poll_flush(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        let mut guard = self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        Pin::new(&mut *guard).poll_flush(cx)
    }

    fn poll_shutdown(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
        let mut guard = self
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        Pin::new(&mut *guard).poll_shutdown(cx)
    }
}

/// Spawns the companion trunk reader and writer tasks over an already-opened [`SerialStream`],
/// purging queued OS tty TX bytes (`ClearBuffer::Output`) on [`LinkHealthState::Stale`] or bounded
/// write timeout.
pub fn spawn_serial_trunk_stream(
    port: SerialStream,
    cfg: TrunkConfig,
) -> Result<CompanionTrunkHandle, TrunkError> {
    let shared = Arc::new(Mutex::new(port));
    let reader = SharedSerialHalf(Arc::clone(&shared));
    let writer = SharedSerialHalf(Arc::clone(&shared));
    let discard_port = shared;
    spawn_companion_trunk_io_internal(
        reader,
        writer,
        cfg,
        move || {
            let guard = discard_port
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            SerialPort::clear(&*guard, ClearBuffer::Output).map_err(std::io::Error::other)
        },
        TrunkPowerInput::HostPoller,
    )
}

/// Opens the configured OS serial port (`8N1` + hardware `RTS`/`CTS`, exclusive lock on Unix) and
/// spawns the companion trunk reader and writer tasks.
pub fn spawn_serial_trunk(cfg: TrunkConfig) -> Result<CompanionTrunkHandle, TrunkError> {
    let port = open_serial_trunk(&cfg)?;
    spawn_serial_trunk_stream(port, cfg)
}

/// Outcome of [`drive_trunk_until_exit`] carrying final health status and telemetry snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrunkRunOutcome {
    pub healthy: bool,
    pub snapshot: TrunkHealthSnapshot,
}

/// Drives a spawned [`CompanionTrunkHandle`] for the `bbnav trunk` CLI lifecycle:
/// - When `duration_ms` is `Some(ms)`, runs until `ms` elapses or the underlying transport closes
///   (`transport_closed`), then shuts down cleanly.
/// - When `duration_ms` is `None`, runs until the underlying transport hits EOF or a fatal
///   read/write I/O error (`transport_closed`), while staying alive across transient MCU silence
///   (`LinkHealthState::Stale` with `transport_closed == false`) so rebooting or hot-plugged MCUs
///   can recover.
/// - When `handle.bench_hold()` is `true` (`--bench-hold`), stages fresh `50 Hz`
///   [`CompanionMode::HoldPosition`] updates strictly on the `command_interval_us` tick while
///   `clock_locked == true` and clears staged commands once on loss of lock; when `false`
///   (default), leaves startup passive (`tx_cmds == 0`).
///
/// Sets `healthy = true` iff the final snapshot is [`LinkHealthState::Healthy`] and
/// `!snapshot.transport_closed`.
pub async fn drive_trunk_until_exit(
    handle: CompanionTrunkHandle,
    duration_ms: Option<u64>,
) -> TrunkRunOutcome {
    drive_trunk_until_exit_or(handle, duration_ms, std::future::pending()).await
}

/// [`drive_trunk_until_exit`] that also shuts the trunk down cleanly when `stop` completes
/// (`bbnav trunk` passes `SIGINT`/`SIGTERM`), so a recorder fed by the tap sees the tap close and
/// finalizes its file.
pub async fn drive_trunk_until_exit_or<S>(
    handle: CompanionTrunkHandle,
    duration_ms: Option<u64>,
    stop: S,
) -> TrunkRunOutcome
where
    S: std::future::Future<Output = ()>,
{
    drive_trunk_until_exit_with_pre_shutdown(handle, duration_ms, stop, || async {}).await
}

/// [`drive_trunk_until_exit_or`] that awaits `pre_shutdown` BEFORE calling
/// [`CompanionTrunkHandle::shutdown`] so co-located tasks (such as the `--dxl-serial` `U2D2`
/// runner executing its `700 ms` `P1_CROUCH_SAFE` descent -> `Torque Enable = 0`) can finish and
/// flush final tap events into `.mcap`/Foxglove before the trunk tap closes.
pub async fn drive_trunk_until_exit_with_pre_shutdown<S, F, Fut>(
    handle: CompanionTrunkHandle,
    duration_ms: Option<u64>,
    stop: S,
    pre_shutdown: F,
) -> TrunkRunOutcome
where
    S: std::future::Future<Output = ()>,
    F: FnOnce() -> Fut,
    Fut: std::future::Future<Output = ()>,
{
    let mut stop = std::pin::pin!(stop);
    let mut health_rx = handle.health_receiver();
    let bench_hold = handle.bench_hold;
    let mut hold_ticker = tokio::time::interval(Duration::from_micros(handle.command_interval_us));
    hold_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

    let initial_snap = *health_rx.borrow_and_update();
    let mut prev_clock_locked = initial_snap.clock_locked;

    let mut deadline =
        duration_ms.map(|ms| Box::pin(tokio::time::sleep(Duration::from_millis(ms))));
    if !initial_snap.transport_closed {
        loop {
            tokio::select! {
                biased;
                () = &mut stop => break,
                () = async {
                    match deadline.as_mut() {
                        Some(sleep) => sleep.await,
                        None => std::future::pending().await,
                    }
                } => break,
                changed = health_rx.changed() => {
                    if changed.is_err() {
                        break;
                    }
                    let snap = *health_rx.borrow_and_update();
                    if snap.transport_closed {
                        break;
                    }
                    if bench_hold && prev_clock_locked && !snap.clock_locked {
                        handle.clear_command_mode();
                    }
                    prev_clock_locked = snap.clock_locked;
                }
                _ = hold_ticker.tick(), if bench_hold => {
                    let snap = *health_rx.borrow();
                    if snap.transport_closed {
                        break;
                    }
                    if snap.clock_locked {
                        let _ = handle.set_command_mode(CompanionMode::HoldPosition);
                    } else if prev_clock_locked {
                        handle.clear_command_mode();
                    }
                    prev_clock_locked = snap.clock_locked;
                }
            }
        }
    }
    pre_shutdown().await;
    let snapshot = handle.shutdown().await;
    let healthy = snapshot.state == LinkHealthState::Healthy && !snapshot.transport_closed;
    TrunkRunOutcome { healthy, snapshot }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bbcore::{
        CommandMux, CrsfInput, FailsafeAction, MuxCommand, NetworkArmReject, NetworkArmRequest,
        RcPolicy, VelocitySetpoint,
    };
    use bbwire::{
        ControlAuthority, HelloFrame, McuTrunkEndpoint, PongFrame, VehicleDomain, WIRE_BUILD_ID,
        WIRE_PROTOCOL_VERSION, WIRE_SCHEMA_HASH, WireDirection, decode_companion_frame,
        encode_mcu_frame, encode_raw_payload_with_header,
    };

    fn sample_mcu_telemetry(
        uptime_us: u64,
        authority: ControlAuthority,
        failsafe_count: u32,
        crc_error_count: u32,
    ) -> McuTelemetry {
        McuTelemetry {
            uptime_us,
            domain: Some(VehicleDomain::Quadcopter),
            param_status: ParamLoadStatus::Loaded,
            active_authority: authority,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Sample {
                sample_mcu_us: uptime_us,
                latest_read_ok: true,
                body_rates_rad_s: [0.02, -0.01, 0.05],
                accel_body_m_s2: [0.0, 0.0, -9.806_65],
                temp_c: 29.0,
            },
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_042,
            failsafe_count,
            crc_error_count,
            schema_mismatch_count: 0,
        }
    }

    fn compute_mcu_us(boot: Instant, offset_us: i64) -> u64 {
        let comp_us = elapsed_us(boot);
        let shifted = i128::from(comp_us) + i128::from(offset_us);
        u64::try_from(shifted.max(0)).unwrap_or(u64::MAX)
    }

    // spec: wire-link / CTS-only trunk stall is bounded by clock-sync lock expiry
    #[test]
    fn cts_only_stall_with_rx_alive_stops_command_encoding_after_sync_age() {
        // CTS-only stall: our Pings never reach the MCU (TX blocked), so no Pong comes back, while
        // MCU telemetry keeps arriving every 4 ms. Oracle: the requirement's 1_000_000 us sync age
        // measured from the last accepted Pong (t4 = 1_000_200), so 2_000_200 is the last locked
        // instant and 2_000_201 the first unlocked one; RX never goes quiet, so never Stale.
        let mut core = CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        let mut mcu_ep = McuTrunkEndpoint::<8>::new();
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

        let (Some(hello), _) = mcu_ep
            .encode_next_outbound(1_000_000, None, &mut mcu_buf)
            .unwrap()
        else {
            panic!("initial Hello must encode");
        };
        core.ingest_rx_bytes(1_000_000, hello);
        let ping0 = core.encode_ping(1_000_000, &mut wire_buf).unwrap();
        let _ = mcu_ep.ingest_rx_bytes(1_000_100, ping0);
        let pong0 = mcu_ep
            .encode_next_pong(1_000_100, &mut mcu_buf)
            .unwrap()
            .unwrap();
        core.ingest_rx_bytes(1_000_200, pong0);
        assert_eq!(core.snapshot(1_000_200).state, LinkHealthState::Healthy);

        let mut queued_cmd: Vec<u8> = Vec::new();
        let mut now_us = 1_000_200_u64;
        while now_us < 2_100_000 {
            now_us += 4_000;
            if now_us % 25_000 < 4_000 {
                // Companion keeps pinging; the bytes sit in the blocked TX path and are dropped here.
                let _ = core.encode_ping(now_us, &mut wire_buf).unwrap();
            }
            let telem = sample_mcu_telemetry(now_us, ControlAuthority::McuFailsafe, 0, 0);
            let wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut mcu_buf).unwrap();
            assert!(core.ingest_rx_bytes(now_us, wire).is_some());

            if now_us == 2_000_200 {
                assert_eq!(core.snapshot(now_us).state, LinkHealthState::Healthy);
                let last = core
                    .encode_command(now_us, CompanionMode::HoldPosition, &mut wire_buf)
                    .unwrap()
                    .expect("exactly 1 s since the last Pong must still encode");
                // This frame is stuck behind CTS; keep it to release later.
                queued_cmd.extend_from_slice(last);
                assert_lapsed(&mut core, 2_000_201, &mut wire_buf);
            }
        }
        assert_lapsed(&mut core, now_us, &mut wire_buf);

        // Release the last queued command when CTS clears, with no Pong in between. Oracle: the
        // mux keeps a command for 200_000 us of producer age; its producer stamp is at most the
        // 2_000_200 staging instant. This is a fresh-source HoldPosition (source age 0) on an
        // RC-optional mux with no RC override: released 10 ms later it is still eligible and takes
        // companion authority; released 249_800+ us later it has expired and the mux stays in failsafe.
        for (release_mcu_us, expected) in [
            (2_010_200_u64, ControlAuthority::CompanionAutonomous),
            (2_250_000_u64, ControlAuthority::McuFailsafe),
        ] {
            let mut mcu = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            assert_eq!(
                mux.step(release_mcu_us - 1).authority(),
                ControlAuthority::McuFailsafe
            );
            let (rx_us, cmd) = mcu
                .ingest_rx_bytes(release_mcu_us, &queued_cmd)
                .latest_command
                .expect("queued command must decode on release");
            assert!(cmd.producer_mcu_us <= 2_000_200);
            mux.update_companion_command(rx_us, cmd);
            assert_eq!(
                mux.step(release_mcu_us).authority(),
                expected,
                "release at {release_mcu_us}"
            );
        }

        fn assert_lapsed(core: &mut CompanionTrunkCore, probe_us: u64, buf: &mut [u8]) {
            let snap = core.snapshot(probe_us);
            assert_eq!(snap.state, LinkHealthState::Syncing);
            assert!(!snap.clock_locked);
            assert!(
                core.encode_command(probe_us, CompanionMode::HoldPosition, buf)
                    .unwrap()
                    .is_none(),
                "no command may encode once the lock lapsed at {probe_us}"
            );
            // Pins the shortcut: RX is alive, so the stale TX purge does not fire.
            assert!(!core.has_pending_stale_tx_purge());
        }
    }

    // spec: telemetry-mcap / Self-describing `.mcap` flight recorder channels
    #[test]
    fn tap_health_stamps_never_move_backwards_across_producers() {
        // The review-reported interleaving: the reader publishes closed health stamped 1_620 us,
        // then a writer tick that sampled its clock earlier publishes 1_455 us.
        let mut core = CompanionTrunkCore::new(200_000, 20_000, 500);
        let (tx, mut rx) = broadcast::channel(8);
        core.set_tap(tx);
        let snap = core.snapshot(0);
        core.publish_tap_health(1_620, snap);
        core.publish_tap_health(1_455, snap);
        core.publish_tap_health(1_700, snap);
        let stamps: Vec<u64> = std::iter::from_fn(|| rx.try_recv().ok())
            .map(|e| match e {
                TrunkTapEvent::Health { companion_us, .. } => companion_us,
                other => panic!("unexpected {other:?}"),
            })
            .collect();
        assert_eq!(stamps, [1_620, 1_620, 1_700]);
    }

    // spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
    #[test]
    fn tap_command_sent_uses_completion_stamp_and_preserves_encode_time_offset_across_sync_expiry()
    {
        let mut core = CompanionTrunkCore::new(200_000, 20_000, 500);
        let (tx, mut rx) = broadcast::channel(16);
        core.set_tap(tx);
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // Lock ClockSync with a peer Hello and symmetric Ping/Pong:
        // t1 = 20_000, t2 = 520_090, t3 = 520_100, t4 = 20_190
        // => midpoint offset = 500_000 us, t3 - t4 = 499_910 us.
        const PEER_NONCE: u32 = 0xCAFE_1120;
        let peer_hello = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame::current(PEER_NONCE)),
            &mut mcu_buf,
        )
        .unwrap();
        assert_eq!(core.ingest_rx_bytes(20_000, peer_hello), None);
        let _ = core.encode_ping(20_000, &mut out).unwrap();
        core.note_ping_sent();
        let pong = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 1,
                t1_companion_tx_us: 20_000,
                t2_mcu_rx_us: 520_090,
                t3_mcu_tx_us: 520_100,
            }),
            &mut mcu_buf,
        )
        .unwrap();
        assert_eq!(core.ingest_rx_bytes(20_190, pong), None);
        assert_eq!(core.snapshot(20_190).offset_us, Some(500_000));

        // 1. Delayed delivery while locked:
        //    encode at now = 100_000, staged_at = 95_000, source = 90_000; deliver at 130_000.
        //    Hand derivation:
        //    |95_000 - 20_190| = 74_810 => skew_bound = ceil(74_810 * 100 / 1_000_000) = 8 us
        //    lower_offset = 499_910 - (25 + 8) = 499_877 => producer_mcu_us = 95_000 + 499_877 = 594_877
        //    source_age_us = 5_000 + ceil(5_000 * 100 / 1_000_000) = 5_001.
        let encoded1 = core
            .encode_command_staged(
                100_000,
                95_000,
                90_000,
                CompanionMode::HoldPosition,
                &mut out,
            )
            .unwrap()
            .expect("locked trunk encodes command 1");
        assert_eq!(
            decode_companion_frame(encoded1).unwrap(),
            CompanionFrame::Command(CompanionCommand {
                seq: 1,
                mcu_session_nonce: PEER_NONCE,
                producer_mcu_us: 594_877,
                source_age_us: 5_001,
                mode: CompanionMode::HoldPosition,
            })
        );
        core.note_command_sent(130_000);
        assert_eq!(
            rx.try_recv().unwrap(),
            TrunkTapEvent::CommandSent {
                tx_companion_us: 130_000,
                clock_offset_us: Some(500_000),
                command: CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: PEER_NONCE,
                    producer_mcu_us: 594_877,
                    source_age_us: 5_001,
                    mode: CompanionMode::HoldPosition,
                },
            }
        );

        // 2. Delayed delivery across ClockSync sync-age expiry (RX alive, no new Pong):
        //    Keep RX alive with telemetry every 100 ms up to 1_010_000 (989_810 us since t4 <= 1 s).
        for comp_us in (200_000..=1_000_000).step_by(100_000) {
            let telem =
                sample_mcu_telemetry(comp_us + 500_000, ControlAuthority::McuFailsafe, 0, 0);
            let wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut mcu_buf).unwrap();
            assert!(core.ingest_rx_bytes(comp_us, wire).is_some());
            let _ = rx.try_recv().unwrap();
        }
        let telem = sample_mcu_telemetry(1_510_000, ControlAuthority::McuFailsafe, 0, 0);
        let wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut mcu_buf).unwrap();
        assert!(core.ingest_rx_bytes(1_010_000, wire).is_some());
        let _ = rx.try_recv().unwrap();
        assert!(core.snapshot(1_010_000).clock_locked);

        //    Encode command 2 at 1_010_000:
        //    |1_010_000 - 20_190| = 989_810 => skew_bound = ceil(989_810 * 100 / 1_000_000) = 99 us
        //    lower_offset = 499_910 - (25 + 99) = 499_786 => producer_mcu_us = 1_010_000 + 499_786 = 1_509_786.
        let encoded2 = core
            .encode_command(1_010_000, CompanionMode::HoldPosition, &mut out)
            .unwrap()
            .expect("still locked at 1_010_000");
        assert_eq!(
            decode_companion_frame(encoded2).unwrap(),
            CompanionFrame::Command(CompanionCommand {
                seq: 2,
                mcu_session_nonce: PEER_NONCE,
                producer_mcu_us: 1_509_786,
                source_age_us: 0,
                mode: CompanionMode::HoldPosition,
            })
        );

        //    Before the write finishes, RX telemetry arrives at 1_025_000 (1_004_810 us since t4 > 1 s),
        //    clearing the ClockSync lock while keeping transport RX alive (no stale purge).
        let telem_late = sample_mcu_telemetry(1_525_000, ControlAuthority::McuFailsafe, 0, 0);
        let wire_late = encode_mcu_frame(&McuFrame::Telemetry(telem_late), &mut mcu_buf).unwrap();
        assert!(core.ingest_rx_bytes(1_025_000, wire_late).is_some());
        let _ = rx.try_recv().unwrap();
        assert!(!core.snapshot(1_025_000).clock_locked);
        assert_eq!(core.snapshot(1_025_000).offset_us, None);

        //    Write completes at 1_035_000 (25 ms after encode): CommandSent carries the completion
        //    stamp AND preserves the encode-time Some(500_000) offset so publish_time stays anchored
        //    to producer_mcu_us rather than collapsing to log_time.
        core.note_command_sent(1_035_000);
        assert_eq!(
            rx.try_recv().unwrap(),
            TrunkTapEvent::CommandSent {
                tx_companion_us: 1_035_000,
                clock_offset_us: Some(500_000),
                command: CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: PEER_NONCE,
                    producer_mcu_us: 1_509_786,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            }
        );
    }

    // spec: telemetry-mcap / Self-describing `.mcap` flight recorder channels
    // spec: telemetry-mcap / Read-only Foxglove WebSocket live telemetry server
    #[test]
    fn parse_trunk_args_recorder_flags_enable_tap_and_bound_sysid() {
        let args = |v: &[&str]| v.iter().map(|s| (*s).to_string()).collect::<Vec<_>>();
        let def = parse_trunk_args(&[]).unwrap();
        assert_eq!(def.tap_capacity, None);
        assert_eq!(def.mcap_out, None);
        assert_eq!(def.foxglove_listen, None);
        assert_eq!(def.sysid, 1);

        let rec =
            parse_trunk_args(&args(&["--mcap-out", "/tmp/run.mcap", "--sysid", "255"])).unwrap();
        assert_eq!(rec.mcap_out, Some(PathBuf::from("/tmp/run.mcap")));
        assert_eq!(rec.sysid, 255);
        assert_eq!(rec.tap_capacity, Some(DEFAULT_TAP_CAPACITY));

        let live = parse_trunk_args(&args(&["--foxglove-listen", "127.0.0.1:8765"])).unwrap();
        assert_eq!(
            live.foxglove_listen,
            Some(SocketAddr::from(([127, 0, 0, 1], 8765)))
        );
        assert_eq!(live.tap_capacity, Some(DEFAULT_TAP_CAPACITY));

        // `--sysid` alone records nothing, so it does not enable the tap.
        assert_eq!(
            parse_trunk_args(&args(&["--sysid", "7"]))
                .unwrap()
                .tap_capacity,
            None
        );

        for bad in [
            &["--sysid", "0"][..],
            &["--sysid", "256"],
            &["--sysid"],
            &["--mcap-out"],
            &["--foxglove-listen", "localhost"],
            &["--foxglove-listen"],
        ] {
            assert!(parse_trunk_args(&args(bad)).is_err(), "{bad:?} accepted");
        }
        let zero_tap = TrunkConfig {
            tap_capacity: Some(0),
            ..TrunkConfig::default()
        };
        assert!(zero_tap.validate().is_err());
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[test]
    fn parse_trunk_args_and_config_validator_enforce_exact_bounds() {
        let def = parse_trunk_args(&[]).unwrap();
        assert_eq!(def.serial_port, "/dev/ttyAMA3");
        assert_eq!(def.baud_rate, 921_600);
        assert_eq!(def.ping_interval_us, 25_000);
        assert_eq!(def.command_interval_us, 20_000);
        assert_eq!(def.stale_timeout_us, 200_000);
        assert_eq!(def.max_rtt_us, DEFAULT_MAX_RTT_US);
        assert_eq!(def.max_slew_us, DEFAULT_MAX_SLEW_US);
        assert_eq!(def.write_timeout_us, DEFAULT_WRITE_TIMEOUT_US);
        assert_eq!(def.duration_ms, None);

        // Portable Jetson / custom serial path + 3 Mbps ceiling + duration.
        let jetson_args = [
            "--serial-port".to_string(),
            "/dev/ttyTHS0".to_string(),
            "--baud".to_string(),
            "3000000".to_string(),
            "--duration-ms".to_string(),
            "250".to_string(),
        ];
        let parsed = parse_trunk_args(&jetson_args).unwrap();
        assert_eq!(parsed.serial_port, "/dev/ttyTHS0");
        assert_eq!(parsed.baud_rate, 3_000_000);
        assert_eq!(parsed.duration_ms, Some(250));
        assert!(build_serial_port_builder(&parsed).is_ok());

        // Exact inclusive baud boundaries: 921_599 rejected, 921_600 accepted, 3_000_000 accepted, 3_000_001 rejected.
        assert!(parse_trunk_args(&["--baud".into(), "921599".into()]).is_err());
        assert!(parse_trunk_args(&["--baud".into(), "921600".into()]).is_ok());
        assert!(parse_trunk_args(&["--baud".into(), "3000000".into()]).is_ok());
        assert!(parse_trunk_args(&["--baud".into(), "3000001".into()]).is_err());

        // Missing / malformed / zero flags rejected.
        assert!(parse_trunk_args(&["--serial-port".into()]).is_err());
        assert!(parse_trunk_args(&["--serial-port".into(), "   ".into()]).is_err());
        assert!(parse_trunk_args(&["--baud".into()]).is_err());
        assert!(parse_trunk_args(&["--baud".into(), "fast".into()]).is_err());
        assert!(parse_trunk_args(&["--duration-ms".into()]).is_err());
        assert!(parse_trunk_args(&["--duration-ms".into(), "0".into()]).is_err());
        assert!(parse_trunk_args(&["--duration-ms".into(), "abc".into()]).is_err());
        assert!(parse_trunk_args(&["--unknown".into()]).is_err());

        for bad_cfg in [
            TrunkConfig {
                ping_interval_us: 0,
                ..TrunkConfig::default()
            },
            TrunkConfig {
                command_interval_us: 0,
                ..TrunkConfig::default()
            },
            TrunkConfig {
                stale_timeout_us: 0,
                ..TrunkConfig::default()
            },
            TrunkConfig {
                max_rtt_us: 0,
                ..TrunkConfig::default()
            },
            TrunkConfig {
                write_timeout_us: 0,
                ..TrunkConfig::default()
            },
        ] {
            assert!(bad_cfg.validate().is_err());
            assert!(matches!(
                build_serial_port_builder(&bad_cfg),
                Err(TrunkError::InvalidConfig(_))
            ));
        }

        // Opening a non-existent device path surfaces SerialOpen with a non-empty Display string.
        let missing_dev = TrunkConfig {
            serial_port: "/dev/bbstack_nonexistent_tty_m1_2b".to_string(),
            ..TrunkConfig::default()
        };
        let err = open_serial_trunk(&missing_dev).unwrap_err();
        assert!(matches!(err, TrunkError::SerialOpen(_)));
        assert!(err.to_string().contains("serial open failed"));
        assert!(
            TrunkError::InvalidConfig("bad".into())
                .to_string()
                .contains("bad")
        );
        assert!(
            TrunkError::Io(std::io::Error::other("broken"))
                .to_string()
                .contains("broken")
        );
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[test]
    fn core_rejects_unmatched_duplicate_and_mismatched_t1_pongs_and_enforces_exact_stale_boundary()
    {
        let mut core = CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        let s0 = core.snapshot(0);
        assert_eq!(s0.state, LinkHealthState::Connecting);
        assert!(!s0.clock_locked);
        assert_eq!(s0.last_rx_age_us, None);

        // Pre-lock command encoding is gated!
        let mut out = [0u8; MAX_WIRE_FRAME_LEN];
        assert!(
            core.encode_command(1_000, CompanionMode::HoldPosition, &mut out)
                .unwrap()
                .is_none()
        );
        assert_eq!(core.snapshot(1_000).tx_commands_sent, 0);

        // Receiving telemetry before first Pong transitions Connecting -> Syncing (NOT Healthy!).
        let telem0 = sample_mcu_telemetry(500_000, ControlAuthority::McuFailsafe, 2, 3);
        let mut tbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let twire = encode_mcu_frame(&McuFrame::Telemetry(telem0), &mut tbuf).unwrap();
        assert_eq!(core.ingest_rx_bytes(10_000, twire), Some(telem0));
        let s_sync = core.snapshot(10_000);
        assert_eq!(s_sync.state, LinkHealthState::Syncing);
        assert_eq!(s_sync.rx_frames_ok, 1);
        assert_eq!(s_sync.rx_telemetry_frames, 1);
        assert_eq!(s_sync.mcu_failsafe_count, 2);
        assert_eq!(s_sync.mcu_crc_error_count, 3);
        assert_eq!(s_sync.mcu_max_loop_dt_us, 1_042);

        // Identify MCU boot via Hello before Ping #1 so ClockSync lock binds to this boot session.
        let hello_wire =
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut tbuf).unwrap();
        assert_eq!(core.ingest_rx_bytes(15_000, hello_wire), None);

        // Emit Ping #1 at t1 = 20_000: encoding stages correlation slot without counting wire delivery yet.
        let pwire = core.encode_ping(20_000, &mut out).unwrap();
        assert_eq!(core.snapshot(20_000).tx_pings_sent, 0);
        core.note_ping_sent();
        assert_eq!(core.snapshot(20_000).tx_pings_sent, 1);
        let pframe = decode_companion_frame(pwire).unwrap();
        assert_eq!(
            pframe,
            CompanionFrame::Ping(PingFrame {
                ping_seq: 1,
                t1_companion_tx_us: 20_000,
            })
        );

        // 1. Unknown ping_seq (99) is rejected as unmatched and does NOT lock ClockSync.
        let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let bad_seq_wire = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 99,
                t1_companion_tx_us: 20_000,
                t2_mcu_rx_us: 520_090,
                t3_mcu_tx_us: 520_100,
            }),
            &mut pong_buf,
        )
        .unwrap();
        core.ingest_rx_bytes(20_190, bad_seq_wire);
        assert!(!core.snapshot(20_190).clock_locked);
        assert_eq!(core.snapshot(20_190).unmatched_pongs, 1);

        // 2. Matching ping_seq (1) with forged/mismatched t1 (20_001 != 20_000) is ALSO rejected
        //    and MUST NOT consume the genuine in-flight Ping #1 slot!
        let bad_t1_wire = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 1,
                t1_companion_tx_us: 20_001,
                t2_mcu_rx_us: 520_090,
                t3_mcu_tx_us: 520_100,
            }),
            &mut pong_buf,
        )
        .unwrap();
        core.ingest_rx_bytes(20_200, bad_t1_wire);
        assert!(!core.snapshot(20_200).clock_locked);
        assert_eq!(core.snapshot(20_200).unmatched_pongs, 2);

        // 3. Genuine Pong #1 (ping_seq = 1, t1 = 20_000, offset = +500_000 us, rtt = 180 us) locks!
        //    t1 = 20_000, t2 = 520_090, t3 = 520_100, t4 = 20_190 ->
        //    rtt = (20_190 - 20_000) - 10 = 180 us
        //    offset = ((520_090 - 20_000) + (520_100 - 20_190)) / 2 = 500_000 us
        let good_pong_wire = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 1,
                t1_companion_tx_us: 20_000,
                t2_mcu_rx_us: 520_090,
                t3_mcu_tx_us: 520_100,
            }),
            &mut pong_buf,
        )
        .unwrap();
        core.ingest_rx_bytes(20_190, good_pong_wire);
        let s_locked = core.snapshot(20_190);
        assert_eq!(s_locked.state, LinkHealthState::Healthy);
        assert!(!s_locked.transport_closed);
        assert!(s_locked.clock_locked);
        assert_eq!(s_locked.offset_us, Some(500_000));
        assert_eq!(s_locked.last_rtt_us, Some(180));
        assert_eq!(s_locked.valid_clock_samples, 1);
        assert_eq!(s_locked.rx_pong_frames, 3);
        assert_eq!(s_locked.unmatched_pongs, 2);

        // 4. Replaying the exact same Pong #1 a second time is rejected because its slot was consumed!
        let replay_pong_wire = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 1,
                t1_companion_tx_us: 20_000,
                t2_mcu_rx_us: 920_090,
                t3_mcu_tx_us: 920_100,
            }),
            &mut pong_buf,
        )
        .unwrap();
        core.ingest_rx_bytes(20_250, replay_pong_wire);
        let s_replay = core.snapshot(20_250);
        assert_eq!(s_replay.offset_us, Some(500_000));
        assert_eq!(s_replay.valid_clock_samples, 1);
        assert_eq!(s_replay.unmatched_pongs, 3);

        // 5. Non-finite CompanionMode (NaN) is rejected without incrementing tx_commands_sent;
        //    valid CompanionMode encodes with exact translated MCU timestamp (now + 500_000) and
        //    increments tx_commands_sent only when note_command_sent() confirms wire delivery.
        let nan_mode = CompanionMode::AutonomousVelocity {
            vx_m_s: f32::NAN,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        assert!(
            core.encode_command(30_000, nan_mode, &mut out)
                .unwrap()
                .is_none()
        );
        assert_eq!(core.snapshot(30_000).tx_commands_sent, 0);

        let valid_mode = CompanionMode::AutonomousVelocity {
            vx_m_s: 1.25,
            vy_m_s: -0.5,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.15,
        };
        let cwire = core
            .encode_command(30_000, valid_mode, &mut out)
            .unwrap()
            .unwrap();
        assert_eq!(core.snapshot(30_000).tx_commands_sent, 0);
        core.note_command_sent(30_000);
        let cframe = decode_companion_frame(cwire).unwrap();
        // `t3 - t4 = 520_100 - 20_190 = 499_910`, `drift_guard = 25 + skew_bound_us(9_810) = 26` -> `lower_offset = 499_884`.
        assert_eq!(
            cframe,
            CompanionFrame::Command(CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 529_884,
                source_age_us: 0,
                mode: valid_mode,
            })
        );
        assert_eq!(core.snapshot(30_000).tx_commands_sent, 1);

        // 6. Exact stale timeout boundary: last_rx_us = 20_250, stale_timeout_us = 200_000.
        //    At 220_250 (age == 200_000), STILL Healthy and commands still encode;
        //    at 220_251 (age == 200_001), Stale, clock_locked invalidated, and commands gated!
        let at_limit = core.snapshot(220_250);
        assert_eq!(at_limit.last_rx_age_us, Some(200_000));
        assert_eq!(at_limit.state, LinkHealthState::Healthy);
        assert!(at_limit.clock_locked);
        assert_eq!(at_limit.offset_us, Some(500_000));
        assert!(
            core.encode_command(220_250, CompanionMode::HoldPosition, &mut out)
                .unwrap()
                .is_some()
        );

        let past_limit = core.snapshot(220_251);
        assert_eq!(past_limit.last_rx_age_us, Some(200_001));
        assert_eq!(past_limit.state, LinkHealthState::Stale);
        assert!(!past_limit.clock_locked);
        assert_eq!(past_limit.offset_us, None);
        assert!(
            core.encode_command(220_251, CompanionMode::HoldPosition, &mut out)
                .unwrap()
                .is_none()
        );

        // 7. Aborted Ping revokes its correlation slot; ring eviction when > MAX_INFLIGHT_PINGS (16)
        //    Pings are sent without Pong evicts the oldest while preserving the newest 16.
        let _ = core.encode_ping(299_000, &mut out).unwrap(); // ping_seq = 2
        core.abort_last_ping();
        let aborted_pong = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 2,
                t1_companion_tx_us: 299_000,
                t2_mcu_rx_us: 799_090,
                t3_mcu_tx_us: 799_100,
            }),
            &mut pong_buf,
        )
        .unwrap();
        core.ingest_rx_bytes(299_190, aborted_pong);
        assert_eq!(core.snapshot(299_190).unmatched_pongs, 4);
        assert!(!core.snapshot(299_190).clock_locked);

        for i in 0..(MAX_INFLIGHT_PINGS as u64 + 1) {
            let _ = core.encode_ping(300_000 + i * 1_000, &mut out).unwrap(); // ping_seq = 3..=19
            core.note_ping_sent();
        }
        assert_eq!(
            core.snapshot(320_000).tx_pings_sent,
            1 + (MAX_INFLIGHT_PINGS as u64 + 1)
        );
        // Ping #3 (sent at 300_000) was evicted by Ping #19:
        let evicted_pong = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 3,
                t1_companion_tx_us: 300_000,
                t2_mcu_rx_us: 800_090,
                t3_mcu_tx_us: 800_100,
            }),
            &mut pong_buf,
        )
        .unwrap();
        core.ingest_rx_bytes(300_200, evicted_pong);
        assert_eq!(core.snapshot(300_200).unmatched_pongs, 5);

        // Ping #4 (sent at 301_000) is still in the ring, re-locks ClockSync, and preserves cumulative valid_clock_samples!
        let surviving_pong = encode_mcu_frame(
            &McuFrame::Pong(PongFrame {
                ping_seq: 4,
                t1_companion_tx_us: 301_000,
                t2_mcu_rx_us: 801_090,
                t3_mcu_tx_us: 801_100,
            }),
            &mut pong_buf,
        )
        .unwrap();
        core.ingest_rx_bytes(301_190, surviving_pong);
        assert!(core.snapshot(301_190).clock_locked);
        assert_eq!(core.snapshot(301_190).valid_clock_samples, 2);

        // Stream closure transitions immediately to Stale + transport_closed and gates commands.
        core.note_stream_closed();
        let closed_snap = core.snapshot(301_190);
        assert_eq!(closed_snap.state, LinkHealthState::Stale);
        assert!(closed_snap.transport_closed);
        assert!(!closed_snap.clock_locked);
        assert!(
            core.encode_command(301_190, CompanionMode::HoldPosition, &mut out)
                .unwrap()
                .is_none()
        );
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn full_duplex_loopback_converges_clock_sync_recovers_from_corruption_and_tracks_stale() {
        let boot = Instant::now();
        let true_mcu_offset_us: i64 = 420_000;

        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let cfg = TrunkConfig::default();
        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, cfg).unwrap();

        // Reject NaN setpoint at handle boundary; stage valid AutonomousVelocity setpoint.
        assert!(!handle.set_command_mode(CompanionMode::AutonomousVelocity {
            vx_m_s: f32::INFINITY,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }));
        let target_mode = CompanionMode::AutonomousVelocity {
            vx_m_s: 2.0,
            vy_m_s: -0.25,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.3,
        };
        assert!(handle.set_command_mode(target_mode));

        // Spawn simulated MCU peer running the real `#![no_std]` `McuTrunkEndpoint` + `CommandMux`,
        // streaming 250 Hz (4 ms) McuTelemetry in fragmented chunks (1, 3, 7 bytes) and injecting
        // periodic CRC-corrupted bursts and silent blackout after 400 ms!
        let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);
        let mcu_peer = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::new();
            let mut telem_ticker = tokio::time::interval(Duration::from_millis(4));
            telem_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

            let mut rx_buf = [0u8; 64];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut telem_ticks: u32 = 0;
            let mut commands_applied: u32 = 0;
            let frag_sizes = [1usize, 3, 7, 13];
            let mut frag_idx = 0usize;

            loop {
                tokio::select! {
                    biased;
                    _ = mcu_stop_rx.changed() => break,
                    read_res = mcu_rx.read(&mut rx_buf) => {
                        let Ok(n) = read_res else { break; };
                        if n == 0 { break; }
                        let in_blackout = (101..=170).contains(&telem_ticks);
                        if in_blackout {
                            // Cable unplugged / MCU brownout: drop incoming & outgoing wire traffic.
                            continue;
                        }
                        // Simulate 90 us one-way wire transit delay on RX.
                        tokio::time::sleep(Duration::from_micros(90)).await;
                        let rx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                        let step = ep.ingest_rx_bytes(rx_mcu_us, &rx_buf[..n]);
                        if let Some((cmd_rx_us, cmd)) = step.latest_command {
                            mux.update_companion_command(cmd_rx_us, cmd);
                            commands_applied += 1;
                        }

                        // Priority Pong drain with 90 us return wire delay (180 us total RTT).
                        while ep.has_pending_pong() {
                            let tx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                            let wire_len = ep.encode_next_pong(tx_mcu_us, &mut wire_buf).unwrap().unwrap().len();
                            tokio::time::sleep(Duration::from_micros(90)).await;
                            // Write in fragmented chunks to prove companion FrameDecoder reassembly!
                            let mut pos = 0;
                            while pos < wire_len {
                                let chunk = frag_sizes[frag_idx % frag_sizes.len()].min(wire_len - pos);
                                frag_idx += 1;
                                mcu_tx.write_all(&wire_buf[pos..pos + chunk]).await.unwrap();
                                pos += chunk;
                            }
                        }
                    }
                    _ = telem_ticker.tick() => {
                        telem_ticks += 1;
                        let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                        let mux_out = mux.step(now_mcu_us);

                        let in_blackout = (101..=170).contains(&telem_ticks);
                        if !in_blackout {
                            // Inject a corrupted COBS frame onto companion RX on ticks 25, 50, 75, 100.
                            if telem_ticks <= 100 && telem_ticks.is_multiple_of(25) {
                                mcu_tx.write_all(&[0x04, 0xDE, 0xAD, 0xBE, 0x00]).await.unwrap();
                            }

                            if ep.is_hello_due(now_mcu_us) {
                                let hlen = ep.encode_hello(now_mcu_us, &mut wire_buf).unwrap().len();
                                mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
                            }

                            let telem = sample_mcu_telemetry(
                                now_mcu_us,
                                mux_out.authority(),
                                mux.transitions().to_mcu_failsafe,
                                ep.crc_error_count(),
                            );
                            let wire_len = ep.encode_telemetry(telem, &mut wire_buf).unwrap().len();
                            let mut pos = 0;
                            while pos < wire_len {
                                let chunk = frag_sizes[frag_idx % frag_sizes.len()].min(wire_len - pos);
                                frag_idx += 1;
                                mcu_tx.write_all(&wire_buf[pos..pos + chunk]).await.unwrap();
                                pos += chunk;
                            }
                        }
                    }
                }
            }

            (ep.rx_frames_ok(), commands_applied, mux.active_authority())
        });

        // Step 380 ms of virtual time across 250 Hz telemetry + 50 Hz producer refreshes + 40 Hz Pings.
        for step in 0..19 {
            if step > 0 {
                assert!(handle.set_command_mode(target_mode));
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        tokio::task::yield_now().await;

        let active_health = handle.latest_health();
        assert_eq!(active_health.state, LinkHealthState::Healthy);
        assert!(!active_health.transport_closed);
        assert!(active_health.clock_locked);
        let est_offset = active_health.offset_us.expect("ClockSync must be locked");
        assert!(
            (est_offset - true_mcu_offset_us).abs() <= 50,
            "expected ClockSync offset within 50 us of {true_mcu_offset_us}, got {est_offset}"
        );
        assert!(
            active_health.rx_telemetry_frames >= 90,
            "expected >= 90 decoded 250 Hz telemetry frames in 380 ms, got {}",
            active_health.rx_telemetry_frames
        );
        assert!(
            active_health.tx_commands_sent >= 17,
            "expected >= 17 gated 50 Hz CompanionCommands in 380 ms, got {}",
            active_health.tx_commands_sent
        );
        assert!(active_health.rx_hello_frames >= 1);
        assert!(active_health.tx_hellos_sent >= 1);
        assert_eq!(active_health.peer_build_id, Some(WIRE_BUILD_ID));
        assert_eq!(active_health.rx_schema_mismatches, 0);
        assert_eq!(active_health.rx_wrong_direction, 0);
        assert_eq!(active_health.rx_decode_errors, 3);
        assert_eq!(active_health.unmatched_pongs, 0);
        assert_eq!(active_health.mcu_crc_error_count, 0);
        assert_eq!(active_health.mcu_schema_mismatch_count, 0);

        let latest_telem = handle
            .latest_telemetry()
            .expect("telemetry must be present");
        assert_eq!(
            latest_telem.active_authority,
            ControlAuthority::CompanionAutonomous
        );

        // Now pause command mode and step to t = 650 ms (inside ticks 101..=170 = 400..680 ms,
        // so MCU has been completely silent for ~250 ms > 200 ms COMPANION_TIMEOUT_US):
        // Companion health MUST transition from Healthy -> Stale even with zero incoming bytes,
        // invalidate clock_locked, and keep tx_commands_sent frozen while cleared!
        let telem_sub = handle.telemetry_receiver();
        let health_sub = handle.health_receiver();
        assert_eq!(*telem_sub.borrow(), Some(latest_telem));
        assert_eq!(health_sub.borrow().state, LinkHealthState::Healthy);

        let cmds_before_clear = active_health.tx_commands_sent;
        handle.clear_command_mode();
        tokio::time::sleep(Duration::from_millis(270)).await;
        tokio::task::yield_now().await;

        let stale_health = handle.latest_health();
        assert_eq!(stale_health.state, LinkHealthState::Stale);
        assert!(!stale_health.transport_closed);
        assert!(!stale_health.clock_locked);
        assert_eq!(stale_health.offset_us, None);
        assert_eq!(stale_health.tx_commands_sent, cmds_before_clear);
        assert!(stale_health.tx_pings_sent > active_health.tx_pings_sent);
        assert!(stale_health.last_rx_age_us.unwrap() > COMPANION_TIMEOUT_US);
        // All 4 injected corrupted frames (ticks 25, 50, 75, 100) were counted without dropping valid frames.
        assert_eq!(stale_health.rx_decode_errors, 4);

        // Re-enable producer refreshes and step past t = 680 ms -> 760 ms: trunk re-locks via fresh Pong
        // and recovers Stale -> Healthy, while MCU reports its blackout failsafe transition!
        for _ in 0..5 {
            assert!(handle.set_command_mode(target_mode));
            tokio::time::sleep(Duration::from_millis(22)).await;
        }
        tokio::task::yield_now().await;

        let recovered_health = handle.latest_health();
        assert_eq!(recovered_health.state, LinkHealthState::Healthy);
        assert!(recovered_health.clock_locked);
        assert!(recovered_health.mcu_failsafe_count >= 1);

        let _ = mcu_stop_tx.send(true);
        let final_snap = handle.shutdown().await;
        assert_eq!(final_snap.state, LinkHealthState::Healthy);
        let (mcu_rx_ok, commands_applied, final_auth) = mcu_peer.await.unwrap();
        assert!(mcu_rx_ok >= 30);
        assert!(commands_applied >= 19);
        assert_eq!(final_auth, ControlAuthority::CompanionAutonomous);
    }

    struct PartialStallThenHealthyWriter {
        captured: Arc<Mutex<Vec<u8>>>,
        stalled: Arc<std::sync::atomic::AtomicBool>,
        wrote_partial: bool,
    }

    impl AsyncWrite for PartialStallThenHealthyWriter {
        fn poll_write(
            mut self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            if self.stalled.load(std::sync::atomic::Ordering::Acquire) {
                if !self.wrote_partial {
                    self.wrote_partial = true;
                    let n = buf.len().min(3);
                    self.captured.lock().unwrap().extend_from_slice(&buf[..n]);
                    return Poll::Ready(Ok(n));
                }
                return Poll::Pending;
            }
            self.captured.lock().unwrap().extend_from_slice(buf);
            Poll::Ready(Ok(buf.len()))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    struct PendingReader;

    impl AsyncRead for PendingReader {
        fn poll_read(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            _buf: &mut ReadBuf<'_>,
        ) -> Poll<std::io::Result<()>> {
            Poll::Pending
        }
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn cts_stalled_writer_bounds_tx_timeout_resyncs_delimiter_and_allows_clean_shutdown() {
        let captured = Arc::new(Mutex::new(Vec::new()));
        let stalled = Arc::new(std::sync::atomic::AtomicBool::new(true));
        let writer = PartialStallThenHealthyWriter {
            captured: Arc::clone(&captured),
            stalled: Arc::clone(&stalled),
            wrote_partial: false,
        };
        let cfg = TrunkConfig {
            write_timeout_us: 5_000,
            ping_interval_us: 25_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(PendingReader, writer, cfg).unwrap();

        // Ping #1 at t = 0 writes 3 partial bytes, then stalls past 5 ms timeout:
        // undelivered Ping MUST NOT increment tx_pings_sent!
        tokio::time::sleep(Duration::from_millis(10)).await;
        tokio::task::yield_now().await;
        assert_eq!(handle.latest_health().tx_write_timeouts, 1);
        assert_eq!(handle.latest_health().tx_pings_sent, 0);

        // Unblock CTS before Ping #2 at t = 25 ms: writer MUST prepend `0x00` ahead of Ping #2 so
        // the 3-byte aborted prefix of Ping #1 terminates cleanly and Ping #2 + startup Hello #1 decode intact!
        stalled.store(false, std::sync::atomic::Ordering::Release);
        tokio::time::sleep(Duration::from_millis(25)).await;
        tokio::task::yield_now().await;

        let final_snap = tokio::time::timeout(Duration::from_millis(20), handle.shutdown())
            .await
            .expect("shutdown must terminate PendingReader and writer promptly");
        assert_eq!(final_snap.tx_write_timeouts, 1);
        assert_eq!(final_snap.tx_pings_sent, 1);
        assert_eq!(final_snap.tx_hellos_sent, 1);

        let wire_bytes = captured.lock().unwrap().clone();
        let mut mcu_ep = McuTrunkEndpoint::<4>::new();
        let step = mcu_ep.ingest_rx_bytes(100_000, &wire_bytes);
        // Aborted 3-byte prefix of Ping #1 terminated by `0x00` -> 1 decode error;
        // Ping #2 + startup Hello #1 immediately following decoded 100% intact -> 2 valid frames, 1 Hello, & 1 Pong queued!
        assert_eq!(step.decode_errors, 1);
        assert_eq!(step.valid_frames, 2);
        assert_eq!(step.hellos_received, 1);
        assert_eq!(step.pongs_queued, 1);
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn teleop_retransmission_preserves_source_timestamp_and_activates_300ms_deadman() {
        // 1. Unit boundary checks on encode_command_with_source across positive & negative offsets.
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Identify MCU boot via Hello, then lock with offset = -1 us (t1=100, t2=99, t3=109, t4=110 -> rtt=0, offset=-1).
            let mcu_hello =
                encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut pong_buf).unwrap();
            core.ingest_rx_bytes(100, mcu_hello);
            let _ = core.encode_ping(100, &mut buf).unwrap();
            let pong = encode_mcu_frame(
                &McuFrame::Pong(PongFrame {
                    ping_seq: 1,
                    t1_companion_tx_us: 100,
                    t2_mcu_rx_us: 99,
                    t3_mcu_tx_us: 109,
                }),
                &mut pong_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(110, pong);
            assert_eq!(core.snapshot(110).offset_us, Some(-1));

            let teleop = CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: -0.25,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.1,
            };
            // Refresh RX at 150_001 us (within 200_000 us of 110 and within 200_000 us of 300_002).
            let telem_wire = encode_mcu_frame(
                &McuFrame::Telemetry(sample_mcu_telemetry(
                    150_000,
                    ControlAuthority::CompanionTeleop,
                    0,
                    0,
                )),
                &mut pong_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(150_001, telem_wire);

            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);

            // With `t3 - t4 = -1` (`t4 = 110`), `CLOCK_DRIFT_GUARD_US = 25`, and `100 ppm` scaling:
            // At `now_comp = 299_915, source = 0` (`now_mcu = 299_914`, `drift_guard = 25 + 30 = 55`,
            // `producer_mcu_us = 299_859`, `source_age_us = 299_915 + 30 = 299_945`), conservative
            // stick age `(299_914 - 299_859) + 299_945 == 300_000` -> active velocity (`!teleop_deadman_active()`),
            // and 1 us later (`now_mcu = 299_915` through `300_000`) a single retained frame clamps to zero velocity!
            let w_at = core
                .encode_command_with_source(299_915, 0, teleop, &mut buf)
                .unwrap()
                .unwrap();
            let cmd_at = CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 299_859,
                source_age_us: 299_945,
                mode: teleop,
            };
            assert_eq!(
                decode_companion_frame(w_at).unwrap(),
                CompanionFrame::Command(cmd_at)
            );
            mux.update_companion_command(299_914, cmd_at);
            let out_at = mux.step(299_914);
            assert!(!out_at.teleop_deadman_active());
            assert_eq!(out_at.authority(), ControlAuthority::CompanionTeleop);

            for mcu_t in [299_915_u64, 300_000] {
                let out_retained_clamp = mux.step(mcu_t);
                assert!(out_retained_clamp.teleop_deadman_active());
                assert_eq!(
                    out_retained_clamp.command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint::ZERO,
                        deadman_active: true,
                    }
                );
            }

            // At now=300_001 and 300_002, source=0 (`source_age_us == 300_032` / `300_033`,
            // `producer_mcu_us = now_comp - 56`): `CommandMux` clamps to zero velocity.
            for (seq, now_comp, rx_mcu, expected_prod_mcu, expected_age) in [
                (2_u32, 300_001_u64, 300_000_u64, 299_945_u64, 300_032_u64),
                (3_u32, 300_002_u64, 300_001_u64, 299_946_u64, 300_033_u64),
            ] {
                let w = core
                    .encode_command_with_source(now_comp, 0, teleop, &mut buf)
                    .unwrap()
                    .unwrap();
                let expected_cmd = CompanionCommand {
                    seq,
                    mcu_session_nonce: 1,
                    producer_mcu_us: expected_prod_mcu,
                    source_age_us: expected_age,
                    mode: teleop,
                };
                assert_eq!(
                    decode_companion_frame(w).unwrap(),
                    CompanionFrame::Command(expected_cmd)
                );
                mux.update_companion_command(rx_mcu, expected_cmd);
                let out = mux.step(rx_mcu);
                assert!(out.teleop_deadman_active());
                assert_eq!(
                    out.command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint::ZERO,
                        deadman_active: true,
                    }
                );
            }
        }

        // 2. Full-duplex paused-time probe through CompanionTrunkHandle + McuTrunkEndpoint + real CommandMux:
        //    an alive teleop relay receives vx = 1 m/s at stick_one_us = 0 and refreshes that frozen
        //    stick source_companion_us at 50 Hz, asserting active motion at 280 ms (<= 300 ms) vs
        //    deadman zero velocity in CompanionTeleop at 340 ms (> 300 ms).
        let boot = Instant::now();
        let true_mcu_offset_us: i64 = 420_000;

        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
        let stick_one_us = handle.now_companion_us();
        let teleop_one = CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        assert!(handle.set_command_mode_at(stick_one_us, teleop_one));

        let mux_shared = Arc::new(Mutex::new(CommandMux::new()));
        let mux_for_peer = Arc::clone(&mux_shared);
        let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);

        let mcu_peer = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            let mut rx_buf = [0u8; 128];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            loop {
                tokio::select! {
                    biased;
                    _ = mcu_stop_rx.changed() => break,
                    read_res = mcu_rx.read(&mut rx_buf) => {
                        let Ok(n) = read_res else { break; };
                        if n == 0 { break; }
                        let rx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                        let step = ep.ingest_rx_bytes(rx_mcu_us, &rx_buf[..n]);
                        if let Some((cmd_rx_us, cmd)) = step.latest_command {
                            mux_for_peer
                                .lock()
                                .unwrap()
                                .update_companion_command(cmd_rx_us, cmd);
                        }
                        while ep.has_pending_pong() {
                            let tx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                            let wire_len = ep.encode_next_pong(tx_mcu_us, &mut wire_buf).unwrap().unwrap().len();
                            mcu_tx.write_all(&wire_buf[..wire_len]).await.unwrap();
                        }
                        if ep.has_pending_hello() {
                            let tx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                            let hlen = ep.encode_hello(tx_mcu_us, &mut wire_buf).unwrap().len();
                            mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
                        }
                    }
                }
            }
        });

        // Step to 280 ms (<= 300_000 us) while alive relay refreshes frozen stick_one_us every 20 ms:
        for step in 0..14 {
            if step > 0 {
                assert!(handle.set_command_mode_at(stick_one_us, teleop_one));
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        tokio::task::yield_now().await;
        {
            let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
            let out_280 = mux_shared.lock().unwrap().step(now_mcu_us);
            assert_eq!(out_280.authority(), ControlAuthority::CompanionTeleop);
            assert!(!out_280.teleop_deadman_active());
            assert_eq!(
                out_280.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint {
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    deadman_active: false,
                }
            );
        }

        // Step to 340 ms (> 300_000 us) WITHOUT new operator stick input while the alive relay keeps
        // refreshing frozen `stick_one_us` at 50 Hz: CommandMux MUST stay in CompanionTeleop (live
        // advancing CompanionCommand stream) while activating the 300 ms deadman zero-velocity clamp!
        let cmds_at_280 = handle.latest_health().tx_commands_sent;
        for _ in 0..3 {
            assert!(handle.set_command_mode_at(stick_one_us, teleop_one));
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        tokio::task::yield_now().await;
        assert!(handle.latest_health().tx_commands_sent > cmds_at_280);
        {
            let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
            let out_340 = mux_shared.lock().unwrap().step(now_mcu_us);
            assert_eq!(out_340.authority(), ControlAuthority::CompanionTeleop);
            assert!(out_340.teleop_deadman_active());
            assert_eq!(
                out_340.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint::ZERO,
                    deadman_active: true,
                }
            );
        }

        // Supplying a fresh teleop update immediately clears the deadman on the next 50 Hz send!
        let teleop_two = CompanionMode::TeleopVelocity {
            vx_m_s: 1.5,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        assert!(handle.set_command_mode(teleop_two));
        tokio::time::sleep(Duration::from_millis(25)).await;
        tokio::task::yield_now().await;
        {
            let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
            let out_365 = mux_shared.lock().unwrap().step(now_mcu_us);
            assert_eq!(out_365.authority(), ControlAuthority::CompanionTeleop);
            assert!(!out_365.teleop_deadman_active());
            assert_eq!(
                out_365.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint {
                        vx_m_s: 1.5,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    deadman_active: false,
                }
            );
        }

        let _ = mcu_stop_tx.send(true);
        let _ = handle.shutdown().await;
        mcu_peer.await.unwrap();
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn shutdown_cancels_pending_stalled_write_immediately_without_hanging() {
        // 1-byte duplex buffer: read 1 byte of the first Ping, leave peer open so writer.write_all
        // stays suspended mid-frame, and verify shutdown completes well inside 10 ms despite the
        // default 50 ms write_timeout_us!
        let (comp_side, mut mcu_side) = tokio::io::duplex(1);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

        let mut one_byte = [0u8; 1];
        let n = tokio::time::timeout(Duration::from_millis(5), mcu_side.read(&mut one_byte))
            .await
            .expect("writer must emit first Ping byte promptly")
            .unwrap();
        assert_eq!(n, 1);
        tokio::task::yield_now().await;

        let final_snap = tokio::time::timeout(Duration::from_millis(10), handle.shutdown())
            .await
            .expect("shutdown must cancel a stalled write immediately without waiting for write_timeout");
        assert_eq!(final_snap.tx_pings_sent, 0);
        assert_eq!(final_snap.tx_write_timeouts, 0);
        drop(mcu_side);
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn mcu_clock_reset_invalidates_hour_ahead_offset_gates_commands_and_relocks() {
        // 1. Unit boundary & independent-clause checks on MCU_TASK_SKEW_TOLERANCE_US (20_000 us)
        // and Pong/McuTelemetry uptime regressions.
        let send_pong = |core: &mut CompanionTrunkCore,
                         _seq: u32,
                         ping_seq: u32,
                         t1: u64,
                         t2: u64,
                         t3: u64,
                         t4: u64| {
            let mut rx_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let bytes = encode_mcu_frame(
                &McuFrame::Pong(PongFrame {
                    ping_seq,
                    t1_companion_tx_us: t1,
                    t2_mcu_rx_us: t2,
                    t3_mcu_tx_us: t3,
                }),
                &mut rx_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(t4, bytes);
        };
        let send_telem = |core: &mut CompanionTrunkCore, _seq: u32, rx_us: u64, uptime_us: u64| {
            let mut rx_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let bytes = encode_mcu_frame(
                &McuFrame::Telemetry(sample_mcu_telemetry(
                    uptime_us,
                    ControlAuthority::CompanionAutonomous,
                    0,
                    0,
                )),
                &mut rx_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(rx_us, bytes);
        };

        // 1a. Telemetry boundary & independent-clause regression checks:
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut out = [0u8; MAX_WIRE_FRAME_LEN];

            // Lock at t3 = 500_070 -> offset = +490_000.
            let _ = core.encode_ping(10_000, &mut out).unwrap();
            send_pong(&mut core, 1, 1, 10_000, 500_060, 500_070, 10_130);
            assert!(core.snapshot(10_130).clock_locked);

            // Exact skew-tolerance boundary (480_070 + 20_000 == 500_070), repeated uptime (== prev_up),
            // and strictly advancing uptime (> prev_up and > prev_t3) MUST NOT invalidate lock.
            send_telem(&mut core, 2, 10_200, 480_070);
            assert!(core.snapshot(10_200).clock_locked);
            send_telem(&mut core, 3, 10_250, 480_070);
            assert!(core.snapshot(10_250).clock_locked);
            send_telem(&mut core, 4, 10_300, 510_000);
            assert!(core.snapshot(10_300).clock_locked);

            // Direct telemetry uptime regression alone (509_998 < 510_000 while 509_998 + 20_000 >= 500_070)
            // MUST invalidate ClockSync lock.
            send_telem(&mut core, 5, 10_350, 509_998);
            assert!(!core.snapshot(10_350).clock_locked);
            assert_eq!(core.snapshot(10_350).state, LinkHealthState::Syncing);

            // Pong-vs-telemetry skew regression alone (last_mcu_telem_uptime_us == None, 480_068 + 20_000 < 500_070)
            // MUST also invalidate ClockSync lock.
            let mut core_skew =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let _ = core_skew.encode_ping(10_000, &mut out).unwrap();
            send_pong(&mut core_skew, 1, 1, 10_000, 500_060, 500_070, 10_130);
            assert!(core_skew.snapshot(10_130).clock_locked);
            send_telem(&mut core_skew, 2, 10_200, 480_068);
            assert!(!core_skew.snapshot(10_200).clock_locked);
        }

        // 1b. Pong non-regression (verified via 500 us slew clamp) & independent-clause regressions:
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut out = [0u8; MAX_WIRE_FRAME_LEN];

            let _ = core.encode_ping(10_000, &mut out).unwrap();
            send_pong(&mut core, 1, 1, 10_000, 500_060, 500_070, 10_130);
            assert_eq!(core.snapshot(10_130).offset_us, Some(490_000));
            send_telem(&mut core, 2, 10_200, 520_070);

            // Exact boundary on BOTH Pong clauses (t3 == prev_t3 == 500_070 AND t3 + 20_000 == prev_up == 520_070)
            // with raw_offset = 488_005: MUST NOT reset, so ClockSync slews by -500 to 489_500!
            let _ = core.encode_ping(12_060, &mut out).unwrap();
            send_pong(&mut core, 3, 2, 12_060, 500_070, 500_070, 12_070);
            assert_eq!(core.snapshot(12_070).offset_us, Some(489_500));

            // Strictly advancing on BOTH Pong clauses (t3 = 525_000 > prev_t3, t3 + 20_000 > prev_up)
            // with raw_offset = 504_995: MUST NOT reset, so ClockSync slews by +500 to 490_000!
            let _ = core.encode_ping(20_000, &mut out).unwrap();
            send_pong(&mut core, 4, 3, 20_000, 525_000, 525_000, 20_010);
            assert_eq!(core.snapshot(20_010).offset_us, Some(490_000));

            // Pong Clause 1 alone (no telemetry seen, t3 = 500_068 < prev_t3 = 500_070):
            // MUST reset and snap directly to raw_offset = 487_995 instead of slewing!
            let mut core_p1 =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let _ = core_p1.encode_ping(10_000, &mut out).unwrap();
            send_pong(&mut core_p1, 1, 1, 10_000, 500_060, 500_070, 10_130);
            let _ = core_p1.encode_ping(12_068, &mut out).unwrap();
            send_pong(&mut core_p1, 2, 2, 12_068, 500_068, 500_068, 12_078);
            assert_eq!(core_p1.snapshot(12_078).offset_us, Some(487_995));

            // Pong Clause 2 alone (t3 = 79_998 > prev_t3 = 20_000, while 79_998 + 20_000 < prev_up = 100_000):
            // MUST reset and snap directly to raw_offset = 59_993 instead of slewing from 9_995!
            let mut core_p2 =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let _ = core_p2.encode_ping(10_000, &mut out).unwrap();
            send_pong(&mut core_p2, 1, 1, 10_000, 20_000, 20_000, 10_010);
            assert_eq!(core_p2.snapshot(10_010).offset_us, Some(9_995));
            send_telem(&mut core_p2, 2, 15_000, 100_000);
            let _ = core_p2.encode_ping(20_000, &mut out).unwrap();
            send_pong(&mut core_p2, 3, 2, 20_000, 79_998, 79_998, 20_010);
            assert_eq!(core_p2.snapshot(20_010).offset_us, Some(59_993));
        }

        // 2. Full-duplex async peer reboot after 1 hour of simulated MCU uptime while companion stays alive:
        let boot = Instant::now();
        let initial_offset_us: i64 = 3_600_000_000; // +1 hour

        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
        assert!(handle.set_command_mode(CompanionMode::AutonomousVelocity {
            vx_m_s: 1.8,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }));

        let reboot_trigger = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let reboot_for_peer = Arc::clone(&reboot_trigger);
        let bad_future_cmds = Arc::new(std::sync::atomic::AtomicU32::new(0));
        let bad_cmds_for_peer = Arc::clone(&bad_future_cmds);
        let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);

        let mcu_peer = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::new();
            let mut current_offset_us = initial_offset_us;
            let mut rebooted = false;
            let mut suppress_pongs_ticks: u8 = 0;

            let mut telem_ticker = tokio::time::interval(Duration::from_millis(4));
            telem_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
            let mut rx_buf = [0u8; 128];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

            loop {
                tokio::select! {
                    biased;
                    _ = mcu_stop_rx.changed() => break,
                    read_res = mcu_rx.read(&mut rx_buf) => {
                        let Ok(n) = read_res else { break; };
                        if n == 0 { break; }
                        let rx_mcu_us = compute_mcu_us(boot, current_offset_us);
                        let step = ep.ingest_rx_bytes(rx_mcu_us, &rx_buf[..n]);
                        if let Some((cmd_rx_us, cmd)) = step.latest_command {
                            if rebooted && cmd.producer_mcu_us > cmd_rx_us.saturating_add(10_000) {
                                bad_cmds_for_peer.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            }
                            mux.update_companion_command(cmd_rx_us, cmd);
                        }
                        if suppress_pongs_ticks == 0 {
                            while ep.has_pending_pong() {
                                let tx_mcu_us = compute_mcu_us(boot, current_offset_us);
                                let wire_len = ep.encode_next_pong(tx_mcu_us, &mut wire_buf).unwrap().unwrap().len();
                                mcu_tx.write_all(&wire_buf[..wire_len]).await.unwrap();
                            }
                        } else {
                            // Drop pre-boot in-flight Pings while MCU is resetting before its first Pong.
                            while ep.has_pending_pong() {
                                let _ = ep.encode_next_pong(rx_mcu_us, &mut wire_buf);
                            }
                        }
                    }
                    _ = telem_ticker.tick() => {
                        if !rebooted && reboot_for_peer.load(std::sync::atomic::Ordering::Acquire) {
                            rebooted = true;
                            ep.reset();
                            mux.reset();
                            // Reset MCU clock to 0 at current companion elapsed_us (negative offset!).
                            current_offset_us = -i64::try_from(elapsed_us(boot)).unwrap();
                            // Emit telemetry for 3 ticks (12 ms) before answering Pongs so companion
                            // sees rebooted telemetry FIRST while < 200 ms non-stale!
                            suppress_pongs_ticks = 3;
                        } else {
                            suppress_pongs_ticks = suppress_pongs_ticks.saturating_sub(1);
                        }

                        let now_mcu_us = compute_mcu_us(boot, current_offset_us);
                        if suppress_pongs_ticks == 0 && ep.is_hello_due(now_mcu_us) {
                            let hlen = ep.encode_hello(now_mcu_us, &mut wire_buf).unwrap().len();
                            mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
                        }
                        let mux_out = mux.step(now_mcu_us);
                        let telem = sample_mcu_telemetry(
                            now_mcu_us,
                            mux_out.authority(),
                            mux.transitions().to_mcu_failsafe,
                            ep.crc_error_count(),
                        );
                        let wire_len = ep.encode_telemetry(telem, &mut wire_buf).unwrap().len();
                        mcu_tx.write_all(&wire_buf[..wire_len]).await.unwrap();
                    }
                }
            }
            (current_offset_us, mux.active_authority())
        });

        // Lock at +1 hour offset for 100 ms.
        tokio::time::sleep(Duration::from_millis(100)).await;
        tokio::task::yield_now().await;
        let pre_reboot = handle.latest_health();
        assert_eq!(pre_reboot.state, LinkHealthState::Healthy);
        assert!((pre_reboot.offset_us.unwrap() - initial_offset_us).abs() <= 50);

        // Trigger sub-200ms MCU reboot at t = 100 ms and inspect during the 8 ms telemetry-only boot window:
        // companion MUST transition Healthy -> Syncing (`!clock_locked`) and gate commands!
        reboot_trigger.store(true, std::sync::atomic::Ordering::Release);
        tokio::time::sleep(Duration::from_millis(8)).await;
        tokio::task::yield_now().await;
        let during_boot = handle.latest_health();
        assert_eq!(during_boot.state, LinkHealthState::Syncing);
        assert!(!during_boot.clock_locked);
        assert_eq!(during_boot.offset_us, None);

        // Advance 60 ms so fresh Ping/Pong locks to the rebooted MCU clock: pre-boot command
        // (`t = 0`, age 168 ms > MCU uptime 68 ms) MUST stay rejected (`McuFailsafe`), then a
        // fresh post-reboot producer update acquires `CompanionAutonomous` cleanly!
        tokio::time::sleep(Duration::from_millis(60)).await;
        tokio::task::yield_now().await;
        let post_reboot = handle.latest_health();
        assert_eq!(post_reboot.state, LinkHealthState::Healthy);
        assert!(post_reboot.clock_locked);
        assert_eq!(
            handle.latest_telemetry().unwrap().active_authority,
            ControlAuthority::McuFailsafe,
            "pre-reboot command must not be clamped to 0 or accepted after MCU clock reset"
        );

        assert!(handle.set_command_mode(CompanionMode::AutonomousVelocity {
            vx_m_s: 1.8,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        }));
        tokio::time::sleep(Duration::from_millis(10)).await;
        tokio::task::yield_now().await;

        let _ = mcu_stop_tx.send(true);
        let _ = handle.shutdown().await;
        let (expected_new_offset_us, final_auth) = mcu_peer.await.unwrap();
        assert!(
            (post_reboot.offset_us.unwrap() - expected_new_offset_us).abs() <= 50,
            "expected re-locked offset near {expected_new_offset_us}, got {:?}",
            post_reboot.offset_us
        );
        assert_eq!(
            bad_future_cmds.load(std::sync::atomic::Ordering::Relaxed),
            0,
            "companion must never transmit +1h timestamps to a rebooted MCU"
        );
        assert_eq!(final_auth, ControlAuthority::CompanionAutonomous);
    }

    struct BrokenPipeWriter;

    impl AsyncWrite for BrokenPipeWriter {
        fn poll_write(
            self: Pin<&mut Self>,
            _cx: &mut Context<'_>,
            _buf: &[u8],
        ) -> Poll<std::io::Result<usize>> {
            Poll::Ready(Err(std::io::Error::from(std::io::ErrorKind::BrokenPipe)))
        }

        fn poll_flush(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }

        fn poll_shutdown(self: Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<std::io::Result<()>> {
            Poll::Ready(Ok(()))
        }
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn terminal_eof_after_frame_and_broken_pipe_terminate_cli_while_transient_silence_recovers()
     {
        // 1. EOF after 1 valid frame in default continuous CLI mode (`duration_ms: None`):
        //    both tasks and `drive_trunk_until_exit` MUST terminate within bounded time with `Err(snap)`.
        {
            let (comp_side, mut mcu_side) = tokio::io::duplex(1024);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

            let peer = tokio::spawn(async move {
                tokio::time::sleep(Duration::from_millis(5)).await;
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                let telem = sample_mcu_telemetry(5_000, ControlAuthority::McuFailsafe, 0, 0);
                let wire = encode_mcu_frame(&McuFrame::Telemetry(telem), &mut wire_buf).unwrap();
                mcu_side.write_all(wire).await.unwrap();
                tokio::time::sleep(Duration::from_millis(15)).await;
                drop(mcu_side); // Trigger EOF at t = 20 ms after 1 valid frame!
            });

            let outcome = tokio::time::timeout(
                Duration::from_millis(50),
                drive_trunk_until_exit(handle, None),
            )
            .await
            .expect("EOF after one frame must terminate CLI within 50 ms");
            peer.await.unwrap();
            assert!(!outcome.healthy);
            assert_eq!(outcome.snapshot.rx_frames_ok, 1);
            assert!(outcome.snapshot.transport_closed);
            assert_eq!(outcome.snapshot.state, LinkHealthState::Stale);
        }

        // 2. Permanent `BrokenPipe` write error terminates both writer and `PendingReader` in bounded time
        //    with `healthy == false` in both continuous (`None`) and bounded (`Some(5_000)`) CLI modes!
        for duration_opt in [None, Some(5_000)] {
            let handle =
                spawn_companion_trunk_io(PendingReader, BrokenPipeWriter, TrunkConfig::default())
                    .unwrap();
            let outcome = tokio::time::timeout(
                Duration::from_millis(20),
                drive_trunk_until_exit(handle, duration_opt),
            )
            .await
            .expect("BrokenPipe write error must terminate CLI immediately");
            assert!(!outcome.healthy);
            assert!(outcome.snapshot.transport_closed);
            assert_eq!(outcome.snapshot.tx_pings_sent, 0);
            assert_eq!(outcome.snapshot.state, LinkHealthState::Stale);
        }

        // 3. Unresponsive open stream (`transport_closed == false`, `state == Connecting`) returns
        //    `healthy == false` when `--duration-ms` expires without ever reaching `Healthy`.
        {
            let (comp_side, _mcu_idle) = tokio::io::duplex(1024);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
            let outcome = tokio::time::timeout(
                Duration::from_millis(100),
                drive_trunk_until_exit(handle, Some(60)),
            )
            .await
            .expect("bounded duration CLI run must exit promptly");
            assert!(!outcome.healthy);
            assert!(!outcome.snapshot.transport_closed);
            assert_eq!(outcome.snapshot.state, LinkHealthState::Connecting);
        }

        // 4. Transient silence (`260 ms > 200 ms` `Stale` with `transport_closed == false`) does NOT
        //    abort `drive_trunk_until_exit`, and returns `healthy == true` once MCU traffic resumes!
        {
            let boot = Instant::now();
            let (comp_side, mcu_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);
            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

            let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);
            let peer = tokio::spawn(async move {
                let mut ep = McuTrunkEndpoint::<8>::new();
                let mut telem_ticker = tokio::time::interval(Duration::from_millis(10));
                telem_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
                let mut rx_buf = [0u8; 128];
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                loop {
                    tokio::select! {
                        biased;
                        _ = mcu_stop_rx.changed() => break,
                        read_res = mcu_rx.read(&mut rx_buf) => {
                            let Ok(n) = read_res else { break; };
                            if n == 0 { break; }
                            let now_us = elapsed_us(boot);
                            if (80_000..=340_000).contains(&now_us) {
                                continue; // Transient 260 ms silence (no EOF!)
                            }
                            let _ = ep.ingest_rx_bytes(now_us, &rx_buf[..n]);
                            while ep.has_pending_pong() {
                                let wire_len = ep.encode_next_pong(now_us, &mut wire_buf).unwrap().unwrap().len();
                                let _ = mcu_tx.write_all(&wire_buf[..wire_len]).await;
                            }
                        }
                        _ = telem_ticker.tick() => {
                            let now_us = elapsed_us(boot);
                            if !(80_000..=340_000).contains(&now_us) {
                                let telem = sample_mcu_telemetry(now_us, ControlAuthority::McuFailsafe, 0, 0);
                                let wire_len = ep.encode_telemetry(telem, &mut wire_buf).unwrap().len();
                                let _ = mcu_tx.write_all(&wire_buf[..wire_len]).await;
                            }
                        }
                    }
                }
            });

            let outcome = tokio::time::timeout(
                Duration::from_millis(520),
                drive_trunk_until_exit(handle, Some(450)),
            )
            .await
            .expect("transient-silence recovery run must finish on duration_ms");
            let _ = mcu_stop_tx.send(true);
            peer.await.unwrap();
            assert!(outcome.healthy);
            assert_eq!(outcome.snapshot.state, LinkHealthState::Healthy);
            assert!(!outcome.snapshot.transport_closed);
            assert!(outcome.snapshot.clock_locked);
        }
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn future_source_timestamp_cannot_defeat_300ms_teleop_deadman_and_relay_origin_ages_setpoints()
     {
        // 1. Unit boundary checks on `CompanionTrunkCore::encode_command_with_source`:
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut out = [0u8; MAX_WIRE_FRAME_LEN];
            let mut rx_buf = [0u8; MAX_WIRE_FRAME_LEN];

            let mcu_hello =
                encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut rx_buf).unwrap();
            core.ingest_rx_bytes(10_000, mcu_hello);
            let _ = core.encode_ping(10_000, &mut out).unwrap();
            let pong = encode_mcu_frame(
                &McuFrame::Pong(PongFrame {
                    ping_seq: 1,
                    t1_companion_tx_us: 10_000,
                    t2_mcu_rx_us: 110_040,
                    t3_mcu_tx_us: 110_060,
                }),
                &mut rx_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(10_100, pong);

            let teleop = CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            };
            // Exact `source == now` and past `source < now` are accepted; future `source > now` is rejected!
            assert!(
                core.encode_command_with_source(100_000, 100_000, teleop, &mut out)
                    .unwrap()
                    .is_some()
            );
            assert!(
                core.encode_command_with_source(100_000, 99_998, teleop, &mut out)
                    .unwrap()
                    .is_some()
            );
            assert!(
                core.encode_command_with_source(100_000, 100_002, teleop, &mut out)
                    .unwrap()
                    .is_none()
            );

            // Non-teleop modes (`HoldPosition`, `AutonomousVelocity`, `Disarmed`) MUST also
            // preserve `source_companion_us` (`now_mcu_us - age_us`, never substituting `now_mcu_us`),
            // accept exact `age_us == 200_000`, and reject `age_us == 200_001`!
            let telem_210k = encode_mcu_frame(
                &McuFrame::Telemetry(sample_mcu_telemetry(
                    310_000,
                    ControlAuthority::CompanionAutonomous,
                    0,
                    0,
                )),
                &mut rx_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(210_000, telem_210k);
            // `t3 - t4 = 110_060 - 10_100 = +99_960`, `t4 = 10_100`:
            // At `now_companion_us = 209_980, source = 10_000` (`raw_age = 199_980`,
            // `scale_interval_upper_bound_us(199_980) == 200_000`, `drift_guard = 25 + 20 = 45`),
            // `producer_mcu_us == 309_895`, whereas `now_companion_us = 209_981` (`scaled_age == 200_001`) rejects!
            for non_teleop_mode in [
                CompanionMode::HoldPosition,
                CompanionMode::AutonomousVelocity {
                    vx_m_s: 1.5,
                    vy_m_s: -0.2,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.1,
                },
                CompanionMode::Disarmed,
            ] {
                let w_exact_200ms = core
                    .encode_command_with_source(209_980, 10_000, non_teleop_mode, &mut out)
                    .unwrap()
                    .expect("exact 200_000 us skew-bounded producer age must still encode");
                match decode_companion_frame(w_exact_200ms).unwrap() {
                    CompanionFrame::Command(cmd) => {
                        assert_eq!(cmd.producer_mcu_us, 309_895);
                        assert_eq!(cmd.source_age_us, 200_000);
                        assert_eq!(cmd.mode, non_teleop_mode);
                    }
                    other => panic!("expected CompanionCommand, got {other:?}"),
                }

                assert!(
                    core.encode_command_with_source(209_981, 10_000, non_teleop_mode, &mut out)
                        .unwrap()
                        .is_none(),
                    "{non_teleop_mode:?} aged 200_001 us (skew-bounded) must be gated instead of re-stamped"
                );
            }
        }

        // 2. Public relay time-origin helpers & startup future-dated teleop probe (`60 s` ahead):
        let t_before_trunk = Instant::now();
        tokio::time::sleep(Duration::from_millis(10)).await;

        let boot = Instant::now();
        let true_mcu_offset_us: i64 = 250_000;
        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
        assert_eq!(handle.companion_us_at(t_before_trunk), None);
        assert_eq!(handle.companion_us_at(boot), Some(0));
        assert_eq!(handle.now_companion_us(), 0);

        let future_teleop = CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        // Staging a future-dated setpoint at startup (`60 s` or `+2 us`) MUST be rejected!
        assert!(!handle.set_command_mode_at(60_000_000, future_teleop));
        assert!(!handle.set_command_mode_at(2, future_teleop));

        let mux_shared = Arc::new(Mutex::new(CommandMux::new()));
        let mux_for_peer = Arc::clone(&mux_shared);
        let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);

        let mcu_peer = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            let mut telem_ticker = tokio::time::interval(Duration::from_millis(4));
            telem_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
            let mut rx_buf = [0u8; 128];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            loop {
                tokio::select! {
                    biased;
                    _ = mcu_stop_rx.changed() => break,
                    read_res = mcu_rx.read(&mut rx_buf) => {
                        let Ok(n) = read_res else { break; };
                        if n == 0 { break; }
                        let rx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                        let step = ep.ingest_rx_bytes(rx_mcu_us, &rx_buf[..n]);
                        if let Some((cmd_rx_us, cmd)) = step.latest_command {
                            mux_for_peer
                                .lock()
                                .unwrap()
                                .update_companion_command(cmd_rx_us, cmd);
                        }
                        while ep.has_pending_pong() {
                            let tx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                            let wire_len = ep.encode_next_pong(tx_mcu_us, &mut wire_buf).unwrap().unwrap().len();
                            let _ = mcu_tx.write_all(&wire_buf[..wire_len]).await;
                        }
                        if ep.has_pending_hello() {
                            let tx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                            let hlen = ep.encode_hello(tx_mcu_us, &mut wire_buf).unwrap().len();
                            let _ = mcu_tx.write_all(&wire_buf[..hlen]).await;
                        }
                    }
                    _ = telem_ticker.tick() => {
                        let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                        let mux_out = mux_for_peer.lock().unwrap().step(now_mcu_us);
                        let telem = sample_mcu_telemetry(now_mcu_us, mux_out.authority(), 0, 0);
                        let wire_len = ep.encode_telemetry(telem, &mut wire_buf).unwrap().len();
                        let _ = mcu_tx.write_all(&wire_buf[..wire_len]).await;
                    }
                }
            }
        });

        // Advance 15 ms: verify relay clock helpers and that rejected startup future teleop never activated.
        tokio::time::sleep(Duration::from_millis(15)).await;
        tokio::task::yield_now().await;
        assert_eq!(handle.now_companion_us(), 15_000);
        assert_eq!(handle.companion_us_at(Instant::now()), Some(15_000));

        // Relay receives packet at `t_packet = Instant::now()` (`15_000 us`), processes for 5 ms (`now = 20_000`),
        // then stages using `companion_us_at(t_packet)` (`15_000 < 20_000`) and also verifies exact `now` (`20_000`):
        let t_packet = Instant::now();
        tokio::time::sleep(Duration::from_millis(5)).await;
        let relay_src_us = handle.companion_us_at(t_packet).unwrap();
        assert_eq!(relay_src_us, 15_000);
        let relay_teleop = CompanionMode::TeleopVelocity {
            vx_m_s: 1.4,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        assert!(handle.set_command_mode_at(handle.now_companion_us(), relay_teleop));
        assert!(handle.set_command_mode_at(relay_src_us, relay_teleop));

        // Attempting to stage a future-dated setpoint (`60 s` or `now + 2`) later MUST return `false`
        // and MUST NOT extend the `300 ms` deadline of `relay_src_us = 15_000`!
        let bogus_future = CompanionMode::TeleopVelocity {
            vx_m_s: 9.9,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        assert!(!handle.set_command_mode_at(handle.now_companion_us() + 2, bogus_future));
        assert!(!handle.set_command_mode_at(60_000_000, bogus_future));
        assert!(!handle.set_command_mode_at(
            0,
            CompanionMode::TeleopVelocity {
                vx_m_s: f32::NAN,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }
        ));

        // At `t = 295 ms` (`age = 280 ms <= 300 ms` from `relay_src_us = 15_000`), while alive relay
        // refreshes `relay_src_us` every 25 ms: still active (`vx = 1.4`).
        for step in 0..11 {
            if step > 0 {
                assert!(handle.set_command_mode_at(relay_src_us, relay_teleop));
            }
            tokio::time::sleep(Duration::from_millis(25)).await;
        }
        tokio::task::yield_now().await;
        {
            let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
            let out_280 = mux_shared.lock().unwrap().step(now_mcu_us);
            assert!(!out_280.teleop_deadman_active());
            assert_eq!(
                out_280.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint {
                        vx_m_s: 1.4,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    deadman_active: false,
                }
            );
        }

        // At `t = 355 ms` (`age = 340 ms > 300 ms` from `relay_src_us = 15_000`), while alive relay
        // continues refreshing `relay_src_us` every 20 ms: deadman MUST fire!
        for _ in 0..3 {
            assert!(handle.set_command_mode_at(relay_src_us, relay_teleop));
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        tokio::task::yield_now().await;
        {
            let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
            let out_340 = mux_shared.lock().unwrap().step(now_mcu_us);
            assert!(out_340.teleop_deadman_active());
            assert_eq!(
                out_340.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint::ZERO,
                    deadman_active: true,
                }
            );
        }

        let _ = mcu_stop_tx.send(true);
        let _ = tokio::time::timeout(Duration::from_millis(50), handle.shutdown())
            .await
            .unwrap();
        mcu_peer.await.unwrap();
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn dropping_handle_or_cancelling_driver_stops_tasks_and_delivers_peer_eof() {
        // 1. Dropping `CompanionTrunkHandle` directly on a live link stops both tasks and closes the
        //    stream so the peer observes EOF within a bounded wait instead of receiving ongoing commands.
        {
            let boot = Instant::now();
            let (comp_side, mcu_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
            assert!(handle.set_command_mode(CompanionMode::AutonomousVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }));

            // Deliver startup MCU Hello first, then exchange Ping/Pong so 50 Hz commands are actively transmitting before drop.
            let mut rx_buf = [0u8; 256];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut ep = McuTrunkEndpoint::<8>::new();
            let hlen = ep.encode_hello(0, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
            for _ in 0..8 {
                if handle.latest_health().rx_hello_frames >= 1 {
                    break;
                }
                tokio::task::yield_now().await;
            }
            while !handle.latest_health().clock_locked {
                let n = tokio::time::timeout(Duration::from_millis(40), mcu_rx.read(&mut rx_buf))
                    .await
                    .unwrap()
                    .unwrap();
                let now_us = elapsed_us(boot);
                let _ = ep.ingest_rx_bytes(now_us, &rx_buf[..n]);
                while ep.has_pending_pong() {
                    let len = ep
                        .encode_next_pong(now_us, &mut wire_buf)
                        .unwrap()
                        .unwrap()
                        .len();
                    mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                }
                tokio::task::yield_now().await;
            }
            tokio::time::sleep(Duration::from_millis(30)).await;
            tokio::task::yield_now().await;
            assert!(handle.latest_health().tx_commands_sent >= 1);

            // Drop the handle WITHOUT calling `.shutdown().await`, while keeping `mcu_tx` open!
            drop(handle);

            // Drain any bytes buffered prior to drop; peer MUST observe `Ok(0)` EOF within 15 ms!
            tokio::time::timeout(Duration::from_millis(15), async {
                loop {
                    let read_n = mcu_rx.read(&mut rx_buf).await.unwrap();
                    if read_n == 0 {
                        break;
                    }
                }
            })
            .await
            .expect("dropping CompanionTrunkHandle must stop writer/reader tasks and deliver EOF");
            drop(mcu_tx);
        }

        // 2. Cancelling `drive_trunk_until_exit(handle, None)` against an open peer also drops the
        //    handle, stops both tasks, and delivers EOF within bounded time.
        {
            let (comp_side, mut mcu_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

            let cancelled = tokio::time::timeout(
                Duration::from_millis(35),
                drive_trunk_until_exit(handle, None),
            )
            .await;
            assert!(cancelled.is_err());

            let mut rx_buf = [0u8; 256];
            tokio::time::timeout(Duration::from_millis(15), async {
                loop {
                    let read_n = mcu_side.read(&mut rx_buf).await.unwrap();
                    if read_n == 0 {
                        break;
                    }
                }
            })
            .await
            .expect("cancelling drive_trunk_until_exit must release the transport and deliver EOF");
        }
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[test]
    fn concurrent_telemetry_borrow_and_fatal_write_preserve_terminal_closure_and_failure() {
        // `reader_task` parks a worker thread synchronously inside `telemetry_tx.send` (step 2).
        // A worker that periodically polls the global queue first can pick `reader_task` while
        // `writer_task` sits in that same worker's LIFO slot, which other workers cannot steal,
        // stranding the writer past the 200 ms windows below (#80). With the global-queue-first
        // poll pushed out of reach, a worker always runs its LIFO slot before taking the reader.
        // `Builder::disable_lifo_slot()` would close this outright but needs `--cfg tokio_unstable`.
        // shortcut: leans on Tokio scheduler internals, switch to disable_lifo_slot() when stable (tokio#4941) or on a CI recurrence
        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .global_queue_interval(u32::MAX)
            .enable_all()
            .build()
            .unwrap();
        rt.block_on(async {
            let boot = Instant::now();
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let (comp_tx, mut mcu_rx) = tokio::io::duplex(4096);

            let cfg = TrunkConfig {
                ping_interval_us: 2_000,
                command_interval_us: 2_000,
                ..TrunkConfig::default()
            };
            let handle = spawn_companion_trunk_io(comp_rx, comp_tx, cfg).unwrap();

            // 1. Bring link to `Healthy` (`clock_locked == true`, 1 telemetry frame received).
            let mut ep = McuTrunkEndpoint::<8>::new();
            let mut rx_buf = [0u8; 256];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let hlen = ep.encode_hello(0, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
            let mut health_rx = handle.health_receiver();
            tokio::time::timeout(Duration::from_millis(200), async {
                while health_rx.borrow_and_update().rx_hello_frames == 0 {
                    health_rx.changed().await.unwrap();
                }
            })
            .await
            .expect("companion must ingest startup Hello before Pong");

            tokio::time::timeout(Duration::from_millis(200), async {
                while !health_rx.borrow_and_update().clock_locked {
                    let n = mcu_rx.read(&mut rx_buf).await.unwrap();
                    let now_us = elapsed_us(boot);
                    let _ = ep.ingest_rx_bytes(now_us, &rx_buf[..n]);
                    while ep.has_pending_pong() {
                        let len = ep
                            .encode_next_pong(now_us, &mut wire_buf)
                            .unwrap()
                            .unwrap()
                            .len();
                        mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                    }
                    tokio::task::yield_now().await;
                }
            })
            .await
            .expect("link must lock ClockSync after startup Hello");
            let now_us = elapsed_us(boot);
            let telem1 = sample_mcu_telemetry(now_us, ControlAuthority::McuFailsafe, 0, 0);
            let len1 = ep.encode_telemetry(telem1, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..len1]).await.unwrap();

            tokio::time::timeout(Duration::from_millis(200), async {
                while health_rx.borrow_and_update().state != LinkHealthState::Healthy {
                    health_rx.changed().await.unwrap();
                }
            })
            .await
            .expect("link must reach Healthy before interleaving probe");

            // 2. Hold a `telemetry_rx.borrow()` read guard on a dedicated OS thread so `reader_task`
            //    blocks inside `telemetry_tx.send(Some(telem))` right after ingesting telemetry #2.
            //    `Healthy` can be published from a Pong alone, before `reader_task` has sent
            //    telemetry #1 into the watch channel; borrowing then would park the reader on
            //    its *first* send and `rx_telemetry_frames` could never reach 2. Wait for
            //    telemetry #1 to land first (the returned guard drops at the end of the statement).
            let mut telem_rx_holder = handle.telemetry_receiver();
            tokio::time::timeout(
                Duration::from_millis(200),
                telem_rx_holder.wait_for(Option::is_some),
            )
            .await
            .expect("telemetry #1 must reach the watch channel before the read guard is taken")
            .unwrap();
            let (acquired_tx, acquired_rx) = std::sync::mpsc::sync_channel(1);
            let (release_tx, release_rx) = std::sync::mpsc::sync_channel(1);
            let holder_thread = std::thread::spawn(move || {
                let _held_telem_ref = telem_rx_holder.borrow();
                acquired_tx.send(()).unwrap();
                release_rx.recv().unwrap();
            });
            acquired_rx.recv().unwrap();

            // 3. Emit telemetry #2 on the healthy link and wait until `writer_task`'s periodic health
            //    update confirms `rx_telemetry_frames >= 2` (proving `reader_task` finished `ingest_rx_bytes`
            //    and is parked in `telemetry_tx.send` ahead of its own health publication!).
            let now2_us = elapsed_us(boot);
            let telem2 = sample_mcu_telemetry(now2_us, ControlAuthority::McuFailsafe, 0, 0);
            let len2 = ep.encode_telemetry(telem2, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..len2]).await.unwrap();

            tokio::time::timeout(Duration::from_millis(200), async {
                while health_rx.borrow_and_update().rx_telemetry_frames < 2 {
                    health_rx.changed().await.unwrap();
                }
            })
            .await
            .expect("writer health tick must confirm reader ingested telemetry #2");

            // 4. Start `drive_trunk_until_exit`, then drop `mcu_rx` so `writer_task` hits `BrokenPipe`
            //    (`FatalIo`) and publishes `Stale` + `transport_closed = true` while reader is still parked.
            let driver = tokio::spawn(drive_trunk_until_exit(handle, None));
            drop(mcu_rx);

            tokio::time::timeout(Duration::from_millis(200), async {
                while !health_rx.borrow_and_update().transport_closed {
                    health_rx.changed().await.unwrap();
                }
            })
            .await
            .expect("writer FatalIo must publish transport_closed = true");
            assert_eq!(health_rx.borrow().state, LinkHealthState::Stale);

            // 5. Release `telemetry_rx.borrow()` so `reader_task` finishes `telemetry_tx.send` and runs
            //    its post-telemetry health publication: it MUST NOT overwrite terminal closure!
            release_tx.send(()).unwrap();
            holder_thread.join().unwrap();

            let outcome = tokio::time::timeout(Duration::from_millis(200), driver)
                .await
                .expect("drive_trunk_until_exit must finish promptly once reader unblocks")
                .unwrap();
            drop(mcu_tx);

            assert!(!outcome.healthy);
            assert!(outcome.snapshot.transport_closed);
            assert_eq!(outcome.snapshot.state, LinkHealthState::Stale);
            assert!(!outcome.snapshot.clock_locked);
            assert!(health_rx.borrow().transport_closed);
            assert_eq!(health_rx.borrow().state, LinkHealthState::Stale);
        });
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn rx_tx_echo_schema_skew_and_session_nonce_reboot_preserve_companion_link_invariants() {
        // 1. Pure serial RX<-TX echo loopback for 300 ms: companion's own `Ping` + `Hello` bytes
        //    looped straight back into companion RX MUST be rejected as `WrongDirection` without
        //    transitioning out of `Connecting`, refreshing `last_rx_age_us`, locking `ClockSync`,
        //    emitting `CompanionCommand`s, or inflating `rx_decode_errors`.
        {
            let (comp_side, echo_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let (mut echo_rx, mut echo_tx) = tokio::io::split(echo_side);

            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
            assert!(handle.set_command_mode(CompanionMode::AutonomousVelocity {
                vx_m_s: 1.5,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }));

            let (stop_tx, mut stop_rx) = watch::channel(false);
            let echo_task = tokio::spawn(async move {
                let mut buf = [0u8; 256];
                loop {
                    tokio::select! {
                        biased;
                        _ = stop_rx.changed() => break,
                        res = echo_rx.read(&mut buf) => {
                            let Ok(n) = res else { break; };
                            if n == 0 { break; }
                            let _ = echo_tx.write_all(&buf[..n]).await;
                        }
                    }
                }
            });

            tokio::time::sleep(Duration::from_millis(300)).await;
            tokio::task::yield_now().await;

            let snap = handle.latest_health();
            assert_eq!(snap.state, LinkHealthState::Connecting);
            assert!(!snap.clock_locked);
            assert_eq!(snap.tx_commands_sent, 0);
            assert!(snap.tx_pings_sent >= 10);
            assert!(snap.tx_hellos_sent >= 1);
            assert!(snap.rx_wrong_direction >= snap.tx_pings_sent + snap.tx_hellos_sent);
            assert_eq!(snap.rx_schema_mismatches, snap.rx_wrong_direction);
            assert_eq!(snap.rx_decode_errors, 0);
            assert_eq!(snap.rx_frames_ok, 0);
            assert_eq!(snap.last_rx_age_us, None);

            let _ = stop_tx.send(true);
            let _ = handle.shutdown().await;
            echo_task.await.unwrap();
        }

        // 2. Pre-deserialize version/schema mismatch accounting and fast `HelloFrame.session_nonce`
        //    reboot invalidation on `CompanionTrunkCore`:
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // UnsupportedVersion (`WIRE_PROTOCOL_VERSION + 1`) and SchemaMismatch (`WIRE_SCHEMA_HASH ^ 1`)
            // in `McuToCompanion` direction increment `rx_schema_mismatches` WITHOUT touching
            // `rx_wrong_direction`, `rx_decode_errors`, or `last_rx_age_us`.
            let ver_skew = encode_raw_payload_with_header(
                WIRE_PROTOCOL_VERSION + 1,
                WireDirection::McuToCompanion.as_byte(),
                WIRE_SCHEMA_HASH,
                &[0xAA, 0x55],
                &mut wire_buf,
            )
            .unwrap();
            assert_eq!(core.ingest_rx_bytes(5_000, ver_skew), None);
            let s_ver = core.snapshot(5_000);
            assert_eq!(s_ver.state, LinkHealthState::Connecting);
            assert_eq!(s_ver.rx_schema_mismatches, 1);
            assert_eq!(s_ver.rx_wrong_direction, 0);
            assert_eq!(s_ver.rx_decode_errors, 0);
            assert_eq!(s_ver.last_rx_age_us, None);

            let hash_skew = encode_raw_payload_with_header(
                WIRE_PROTOCOL_VERSION,
                WireDirection::McuToCompanion.as_byte(),
                WIRE_SCHEMA_HASH ^ 1,
                &[0xAA, 0x55],
                &mut wire_buf,
            )
            .unwrap();
            assert_eq!(core.ingest_rx_bytes(6_000, hash_skew), None);
            let s_hash = core.snapshot(6_000);
            assert_eq!(s_hash.state, LinkHealthState::Connecting);
            assert_eq!(s_hash.rx_schema_mismatches, 2);
            assert_eq!(s_hash.rx_wrong_direction, 0);
            assert_eq!(s_hash.rx_decode_errors, 0);
            assert_eq!(s_hash.last_rx_age_us, None);

            // Ingest MCU HelloFrame with `session_nonce = 0x1111_2222`, then lock ClockSync.
            let hello_boot1 = encode_mcu_frame(
                &McuFrame::Hello(HelloFrame::current(0x1111_2222)),
                &mut wire_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(9_500, hello_boot1);
            let _ = core.encode_ping(10_000, &mut wire_buf).unwrap();
            let pong = encode_mcu_frame(
                &McuFrame::Pong(PongFrame {
                    ping_seq: 1,
                    t1_companion_tx_us: 10_000,
                    t2_mcu_rx_us: 510_050,
                    t3_mcu_tx_us: 510_060,
                }),
                &mut wire_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(10_110, pong);
            let s_boot1 = core.snapshot(10_200);
            assert_eq!(s_boot1.state, LinkHealthState::Healthy);
            assert!(s_boot1.clock_locked);
            assert_eq!(s_boot1.rx_hello_frames, 1);
            assert_eq!(s_boot1.peer_build_id, Some(WIRE_BUILD_ID));

            // Repeating the SAME `session_nonce` (`1 Hz` periodic Hello) preserves ClockSync lock!
            let hello_same = encode_mcu_frame(
                &McuFrame::Hello(HelloFrame::current(0x1111_2222)),
                &mut wire_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(11_200, hello_same);
            assert!(core.snapshot(11_200).clock_locked);
            assert_eq!(core.snapshot(11_200).rx_hello_frames, 2);

            // Changed `session_nonce` (`0x3333_4444`) immediately invalidates ClockSync lock and
            // gates `encode_command` even before any telemetry/Pong uptime regression is seen!
            let hello_reboot = encode_mcu_frame(
                &McuFrame::Hello(HelloFrame::current(0x3333_4444)),
                &mut wire_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(11_500, hello_reboot);
            let s_reboot = core.snapshot(11_500);
            assert_eq!(s_reboot.state, LinkHealthState::Syncing);
            assert!(!s_reboot.clock_locked);
            assert_eq!(s_reboot.offset_us, None);
            assert_eq!(s_reboot.rx_hello_frames, 3);
            assert!(
                core.encode_command(11_600, CompanionMode::HoldPosition, &mut wire_buf)
                    .unwrap()
                    .is_none()
            );
        }
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    // spec: openspec/specs/wire-link/spec.md#Requirement: Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn cold_mcu_reinit_with_boot_entropy_invalidates_locked_companion_clock_sync() {
        use bbwire::{
            BOOT_ENTROPY_DEADLINE_US, BOOT_ENTROPY_MAX_POLLS, BootEntropyError, BootEntropyPoll,
            BootEntropySource, DEFAULT_PENDING_PONGS, McuTrunkEndpoint,
            collect_bounded_boot_entropy, derive_boot_session_nonce,
        };

        struct SimBootRng<'a> {
            now_us: u64,
            step_us: u64,
            osc_ready: bool,
            polls: &'a [BootEntropyPoll],
            idx: usize,
            osc_started: bool,
            enabled: bool,
            disabled: bool,
        }

        impl BootEntropySource for SimBootRng<'_> {
            fn now_us(&mut self) -> u64 {
                self.now_us
            }

            fn start_oscillator(&mut self) {
                self.osc_started = true;
                self.disabled = false;
            }

            fn is_oscillator_ready(&mut self) -> bool {
                if !self.osc_ready {
                    self.now_us = self.now_us.saturating_add(self.step_us);
                    return false;
                }
                true
            }

            fn enable(&mut self) {
                self.enabled = true;
                self.disabled = false;
            }

            fn reset(&mut self) {}

            fn poll_word(&mut self) -> BootEntropyPoll {
                self.now_us = self.now_us.saturating_add(self.step_us);
                let out = self
                    .polls
                    .get(self.idx)
                    .copied()
                    .unwrap_or(BootEntropyPoll::NotReady);
                self.idx += 1;
                out
            }

            fn disable(&mut self) {
                self.enabled = false;
                self.osc_started = false;
                self.disabled = true;
            }
        }

        let mut core = CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        let mut comp_tx = [0u8; MAX_WIRE_FRAME_LEN];
        let mut mcu_tx = [0u8; MAX_WIRE_FRAME_LEN];

        // Cold MCU boot #1 at young uptime (`8_000 us`) using initialized TRNG + UID + tick words:
        let boot1_polls = [
            BootEntropyPoll::Ready(0x1111_2222),
            BootEntropyPoll::Ready(0xA1B2_C3D4),
            BootEntropyPoll::Ready(0x5566_7788),
        ];
        let mut rng_boot1 = SimBootRng {
            now_us: 100,
            step_us: 5,
            osc_ready: true,
            polls: &boot1_polls,
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        let [trng1_lo, trng1_hi] = collect_bounded_boot_entropy(
            &mut rng_boot1,
            BOOT_ENTROPY_DEADLINE_US,
            BOOT_ENTROPY_MAX_POLLS,
        )
        .unwrap();
        assert!(rng_boot1.disabled);

        let mut mcu_boot1 = McuTrunkEndpoint::<DEFAULT_PENDING_PONGS>::new();
        mcu_boot1.reseed_session_nonce(derive_boot_session_nonce(&[
            trng1_lo,
            trng1_hi,
            0x3800_1900,
            8_000,
            1,
        ]));

        let comp_hello1 = core.encode_hello(10_000, &mut comp_tx).unwrap();
        core.note_hello_sent(10_000);
        assert!(!core.is_hello_due(10_500));
        let _ = mcu_boot1.ingest_rx_bytes(8_000, comp_hello1);

        let mcu_hello1 = mcu_boot1.encode_hello(8_000, &mut mcu_tx).unwrap();
        assert_eq!(core.ingest_rx_bytes(10_050, mcu_hello1), None);

        let ping1 = core.encode_ping(10_100, &mut comp_tx).unwrap();
        core.note_ping_sent();
        let _ = mcu_boot1.ingest_rx_bytes(8_120, ping1);
        let pong1 = mcu_boot1
            .encode_next_pong(8_140, &mut mcu_tx)
            .unwrap()
            .unwrap();
        assert_eq!(core.ingest_rx_bytes(10_160, pong1), None);

        let s_locked = core.snapshot(10_200);
        assert_eq!(s_locked.state, LinkHealthState::Healthy);
        assert!(s_locked.clock_locked);
        let cmd1 = core
            .encode_command(10_500, CompanionMode::HoldPosition, &mut comp_tx)
            .unwrap()
            .expect("locked trunk must emit CompanionCommand");
        core.note_command_sent(10_500);
        let rx_cmd1 = mcu_boot1.ingest_rx_bytes(8_530, cmd1);
        assert_eq!(rx_cmd1.latest_command.map(|(_, c)| c.seq), Some(1));

        // Simulate a cold MCU reset (`McuTrunkEndpoint::new()` + fresh initialized TRNG words, NOT
        // `.reset()`), coming online at `uptime_us = 9_000 us` (`> 8_140 us`, so no uptime
        // regression occurs) and `12_000 us` companion time (`1_840 us` after lock, well inside
        // `200_000 us` stale timeout).
        let boot2_polls = [
            BootEntropyPoll::Ready(0x9999_AAAA),
            BootEntropyPoll::Ready(0xF0E1_D2C3),
            BootEntropyPoll::Ready(0x7B8C_9DAE),
        ];
        let mut rng_boot2 = SimBootRng {
            now_us: 100,
            step_us: 5,
            osc_ready: true,
            polls: &boot2_polls,
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        let [trng2_lo, trng2_hi] = collect_bounded_boot_entropy(
            &mut rng_boot2,
            BOOT_ENTROPY_DEADLINE_US,
            BOOT_ENTROPY_MAX_POLLS,
        )
        .unwrap();
        assert!(rng_boot2.disabled);

        let mut mcu_boot2 = McuTrunkEndpoint::<DEFAULT_PENDING_PONGS>::new();
        mcu_boot2.reseed_session_nonce(derive_boot_session_nonce(&[
            trng2_lo,
            trng2_hi,
            0x3800_1900,
            9_000,
            1,
        ]));
        assert_ne!(mcu_boot1.session_nonce(), mcu_boot2.session_nonce());

        let mcu_hello2 = mcu_boot2.encode_hello(9_000, &mut mcu_tx).unwrap();
        assert_eq!(core.ingest_rx_bytes(12_000, mcu_hello2), None);

        let s_reboot = core.snapshot(12_000);
        assert_eq!(s_reboot.state, LinkHealthState::Syncing);
        assert!(!s_reboot.clock_locked);
        assert_eq!(s_reboot.offset_us, None);
        assert!(
            core.is_hello_due(12_000),
            "MCU session_nonce change must schedule an immediate companion Hello reply"
        );
        assert!(
            core.encode_command(12_100, CompanionMode::HoldPosition, &mut comp_tx)
                .unwrap()
                .is_none(),
            "commands must stay gated immediately after cold MCU reset until ClockSync re-locks"
        );

        // Fresh handshake + Ping/Pong with `mcu_boot2` re-locks ClockSync and resumes command flow.
        let comp_hello2 = core.encode_hello(12_150, &mut comp_tx).unwrap();
        core.note_hello_sent(12_150);
        let _ = mcu_boot2.ingest_rx_bytes(9_150, comp_hello2);

        let ping2 = core.encode_ping(12_200, &mut comp_tx).unwrap();
        core.note_ping_sent();
        let _ = mcu_boot2.ingest_rx_bytes(9_220, ping2);
        let pong2 = mcu_boot2
            .encode_next_pong(9_240, &mut mcu_tx)
            .unwrap()
            .unwrap();
        assert_eq!(core.ingest_rx_bytes(12_260, pong2), None);

        let s_relocked = core.snapshot(12_300);
        assert_eq!(s_relocked.state, LinkHealthState::Healthy);
        assert!(s_relocked.clock_locked);
        assert_eq!(s_relocked.offset_us, Some(-3_000));
        let cmd2 = core
            .encode_command(12_400, CompanionMode::HoldPosition, &mut comp_tx)
            .unwrap()
            .expect("re-locked trunk must resume CompanionCommand transmission");
        core.note_command_sent(12_400);
        let rx_cmd2 = mcu_boot2.ingest_rx_bytes(9_420, cmd2);
        assert_eq!(rx_cmd2.latest_command.map(|(_, c)| c.seq), Some(2));
        assert_eq!(rx_cmd2.latest_transport_rx_mcu_us, Some(9_420));

        // Simulate cold MCU boot #3 where either:
        // (a) the dedicated entropy oscillator (`HSI48`) never becomes ready upstream of RNG enable,
        // (b) hardware RNG never sets DRDY, or
        // (c) hardware RNG asserts a persistent fault:
        // acquisition terminates within `BOOT_ENTROPY_DEADLINE_US` (`2_000 us`), `bbpilot` keeps
        // `UART7` companion trunk offline (advertising zero `HelloFrame` / `Pong`), and the
        // disarmed `1 kHz` reflex loop (`CommandMux`) steps immediately while `CompanionTrunkCore`
        // transitions cleanly to `Stale` (`!clock_locked`) past `200_000 us`.
        let mut osc_never_ready = SimBootRng {
            now_us: 500,
            step_us: 250,
            osc_ready: false,
            polls: &boot1_polls,
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        assert_eq!(
            collect_bounded_boot_entropy(
                &mut osc_never_ready,
                BOOT_ENTROPY_DEADLINE_US,
                BOOT_ENTROPY_MAX_POLLS,
            ),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert_eq!(
            osc_never_ready.idx, 0,
            "RNG must not be polled when HSI48 never readies"
        );
        assert!(!osc_never_ready.enabled);
        assert!(!osc_never_ready.osc_started);
        assert!(osc_never_ready.disabled);
        assert!(osc_never_ready.now_us <= 500 + BOOT_ENTROPY_DEADLINE_US + 250);

        // Verify the disarmed 1 kHz reflex loop (`CommandMux`) runs normally while trunk stays offline:
        let mut offline_mux = bbcore::CommandMux::new();
        let mux_out = offline_mux.step(osc_never_ready.now_us + 1_000);
        assert!(!mux_out.safe_envelope().is_armed());
        assert_eq!(mux_out.authority(), bbwire::ControlAuthority::McuFailsafe);

        let mut rng_never_ready = SimBootRng {
            now_us: 500,
            step_us: 250,
            osc_ready: true,
            polls: &[],
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        assert_eq!(
            collect_bounded_boot_entropy(
                &mut rng_never_ready,
                BOOT_ENTROPY_DEADLINE_US,
                BOOT_ENTROPY_MAX_POLLS,
            ),
            Err(BootEntropyError::DeadlineExceeded)
        );
        assert!(rng_never_ready.disabled);
        assert!(rng_never_ready.now_us <= 500 + BOOT_ENTROPY_DEADLINE_US + 250);

        let fault_polls = [BootEntropyPoll::HardwareFault; 5];
        let mut rng_fault = SimBootRng {
            now_us: 500,
            step_us: 10,
            osc_ready: true,
            polls: &fault_polls,
            idx: 0,
            osc_started: false,
            enabled: false,
            disabled: false,
        };
        assert_eq!(
            collect_bounded_boot_entropy(
                &mut rng_fault,
                BOOT_ENTROPY_DEADLINE_US,
                BOOT_ENTROPY_MAX_POLLS,
            ),
            Err(BootEntropyError::HardwareFault)
        );
        assert!(rng_fault.disabled);

        // With MCU trunk held offline on boot #3, companion receives no further MCU frames and
        // drops out of `Healthy` -> `Stale` once `COMPANION_TIMEOUT_US` (`200_000 us`) elapses.
        let s_stale = core.snapshot(12_260 + 200_001);
        assert_eq!(s_stale.state, LinkHealthState::Stale);
        assert!(
            core.encode_command(12_260 + 200_001, CompanionMode::HoldPosition, &mut comp_tx)
                .unwrap()
                .is_none(),
            "stale trunk with MCU UART7 offline must gate CompanionCommand transmission"
        );
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    // spec: crsf-mux / Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
    #[tokio::test(start_paused = true)]
    async fn uncommanded_trunk_startup_and_dead_producer_across_all_modes_reach_mcu_failsafe_within_200ms()
     {
        // 1. Uncommanded startup + dead producer across AutonomousVelocity, HoldPosition, and TeleopVelocity:
        //    - When `bbnav::trunk` starts with NO producer staging commands (`None`), it locks `ClockSync`
        //      and reaches `LinkHealthState::Healthy`, emits ZERO `CompanionCommand` frames, keeps the MCU
        //      in `McuFailsafe`, and refuses both RC companion-backed arming (`override_switch_active == false`)
        //      and `request_network_arm` (`CompanionUnhealthyOrUnlocked`).
        //    - When an active producer refreshes `AutonomousVelocity`, `HoldPosition`, or `TeleopVelocity`
        //      on a launched `Quadcopter` (`RcPolicy::Optional`) and then stops updating while `bbnav::trunk`
        //      continues exchanging `40 Hz` `Ping`/`Pong` and `1 Hz` `Hello`, zero further `CompanionCommand`
        //      frames are transmitted and `CommandMux` enters `MuxCommand::McuFailsafe(LevelDescent)` within
        //      `<= 200_000 us` (+ discrete loop step) while `LinkHealthState` stays `Healthy`.
        {
            let boot = Instant::now();
            let true_mcu_offset_us: i64 = 500_000;

            let (comp_side, mcu_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
            let mux_shared = Arc::new(Mutex::new(CommandMux::with_rc_policy(
                VehicleDomain::Quadcopter,
                RcPolicy::Optional,
            )));
            let mux_for_peer = Arc::clone(&mux_shared);
            let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);

            let mcu_peer = tokio::spawn(async move {
                let mut ep = McuTrunkEndpoint::<8>::new();
                let mut telem_ticker = tokio::time::interval(Duration::from_millis(4));
                telem_ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
                let mut rx_buf = [0u8; 128];
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                loop {
                    tokio::select! {
                        biased;
                        _ = mcu_stop_rx.changed() => break,
                        read_res = mcu_rx.read(&mut rx_buf) => {
                            let Ok(n) = read_res else { break; };
                            if n == 0 { break; }
                            let rx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                            let step = ep.ingest_rx_bytes(rx_mcu_us, &rx_buf[..n]);
                            if let Some((cmd_rx_us, cmd)) = step.latest_command {
                                mux_for_peer
                                    .lock()
                                    .unwrap()
                                    .update_companion_command(cmd_rx_us, cmd);
                            }
                            while ep.has_pending_pong() {
                                let tx_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                                let wire_len = ep
                                    .encode_next_pong(tx_mcu_us, &mut wire_buf)
                                    .unwrap()
                                    .unwrap()
                                    .len();
                                mcu_tx.write_all(&wire_buf[..wire_len]).await.unwrap();
                            }
                        }
                        _ = telem_ticker.tick() => {
                            let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                            if ep.is_hello_due(now_mcu_us) {
                                let hlen = ep.encode_hello(now_mcu_us, &mut wire_buf).unwrap().len();
                                mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
                            }
                            let mux_out = mux_for_peer.lock().unwrap().step(now_mcu_us);
                            let telem = sample_mcu_telemetry(now_mcu_us, mux_out.authority(), 0, 0);
                            let wire_len = ep.encode_telemetry(telem, &mut wire_buf).unwrap().len();
                            mcu_tx.write_all(&wire_buf[..wire_len]).await.unwrap();
                        }
                    }
                }
            });

            // Phase A: Run 300 ms with NO producer calls (`bbnav trunk` diagnostics-only).
            tokio::time::sleep(Duration::from_millis(300)).await;
            tokio::task::yield_now().await;

            let uncommanded_health = handle.latest_health();
            assert_eq!(uncommanded_health.state, LinkHealthState::Healthy);
            assert!(uncommanded_health.clock_locked);
            assert!(uncommanded_health.tx_pings_sent >= 10);
            assert_eq!(
                uncommanded_health.tx_commands_sent, 0,
                "uncommanded bbnav::trunk must emit zero CompanionCommand frames"
            );
            {
                let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                let mut mux = mux_shared.lock().unwrap();
                let out = mux.step(now_mcu_us);
                assert_eq!(out.authority(), ControlAuthority::McuFailsafe);
                assert!(!mux.is_armed());
                assert_eq!(
                    mux.request_network_arm(
                        now_mcu_us,
                        NetworkArmRequest {
                            seq: 1,
                            timestamp_us: now_mcu_us,
                            clock_locked: true,
                            vehicle_stationary: true,
                        },
                    ),
                    Err(NetworkArmReject::CompanionUnhealthyOrUnlocked)
                );
                // Pilot flipping `arm_switch_active: false -> true` without RC override must also
                // be rejected because no companion command producer is active!
                mux.update_crsf(CrsfInput {
                    last_frame_us: now_mcu_us,
                    last_link_stats_us: now_mcu_us,
                    link_stats_timeout: bbcore::RcLinkStatsTimeout::Crsf300Ms,
                    link_quality: 100,
                    arm_switch_active: false,
                    override_switch_active: false,
                    aux_posture_stand: false,
                    roll_norm: 0.0,
                    pitch_norm: 0.0,
                    yaw_norm: 0.0,
                    throttle_norm: 0.0,
                });
                mux.update_crsf(CrsfInput {
                    last_frame_us: now_mcu_us + 1,
                    last_link_stats_us: now_mcu_us + 1,
                    link_stats_timeout: bbcore::RcLinkStatsTimeout::Crsf300Ms,
                    link_quality: 100,
                    arm_switch_active: true,
                    override_switch_active: false,
                    aux_posture_stand: false,
                    roll_norm: 0.0,
                    pitch_norm: 0.0,
                    yaw_norm: 0.0,
                    throttle_norm: 0.0,
                });
                assert!(
                    !mux.is_armed(),
                    "uncommanded trunk must not satisfy pre-arm active command-source gate"
                );
                // Clear RC frame before network-arming under RcPolicy::Optional.
                mux.reset();
            }

            // Phase B: Arm cleanly via `Disarmed` -> neutral `HoldPosition` -> `request_network_arm`,
            // then fly > 500 ms in `AutonomousVelocity` so `has_launched() == true` (`LevelDescent` P4).
            assert!(handle.set_command_mode(CompanionMode::Disarmed));
            tokio::time::sleep(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
            assert!(handle.set_command_mode(CompanionMode::HoldPosition));
            tokio::time::sleep(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
            {
                let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                let mut mux = mux_shared.lock().unwrap();
                mux.request_network_arm(
                    now_mcu_us,
                    NetworkArmRequest {
                        seq: 2,
                        timestamp_us: now_mcu_us,
                        clock_locked: true,
                        vehicle_stationary: true,
                    },
                )
                .expect("fresh Disarmed -> HoldPosition producer must permit network arming");
                assert!(mux.is_armed());
            }

            let auto_vel = CompanionMode::AutonomousVelocity {
                vx_m_s: 1.8,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            };
            // Refresh `AutonomousVelocity` every 20 ms for 560 ms (> 500 ms LAUNCH_DWELL_US).
            for _ in 0..28 {
                assert!(handle.set_command_mode(auto_vel));
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            tokio::task::yield_now().await;
            assert!(mux_shared.lock().unwrap().has_launched());

            // Phase C: Prove each mode (`AutonomousVelocity`, `HoldPosition`, `TeleopVelocity`) holds
            // authority while refreshed and reaches `MuxCommand::McuFailsafe(LevelDescent)` within
            // `<= 200 ms` (+ loop step) when the producer dies while `40 Hz` `Ping`s continue!
            for (dead_mode, expected_auth) in [
                (auto_vel, ControlAuthority::CompanionAutonomous),
                (
                    CompanionMode::HoldPosition,
                    ControlAuthority::CompanionAutonomous,
                ),
                (
                    CompanionMode::TeleopVelocity {
                        vx_m_s: 1.6,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.1,
                    },
                    ControlAuthority::CompanionTeleop,
                ),
            ] {
                // Establish/re-establish companion authority via 3 fresh 20 ms producer updates.
                for _ in 0..3 {
                    assert!(handle.set_command_mode(dead_mode));
                    tokio::time::sleep(Duration::from_millis(20)).await;
                }
                assert!(handle.set_command_mode(dead_mode));
                tokio::task::yield_now().await;
                let cmds_at_producer_death = handle.latest_health().tx_commands_sent;
                let pings_at_producer_death = handle.latest_health().tx_pings_sent;

                // At +195 ms after last producer update (`<= 200_000 us`): still under companion authority,
                // zero extra `CompanionCommand`s sent, while `40 Hz` `Ping`s keep flowing!
                tokio::time::sleep(Duration::from_millis(195)).await;
                tokio::task::yield_now().await;
                {
                    let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                    let out_195 = mux_shared.lock().unwrap().step(now_mcu_us);
                    assert_eq!(
                        out_195.authority(),
                        expected_auth,
                        "{dead_mode:?} must still hold {expected_auth:?} at +195 ms"
                    );
                }
                assert_eq!(
                    handle.latest_health().tx_commands_sent,
                    cmds_at_producer_death,
                    "bbnav::trunk must emit zero extra CompanionCommands after {dead_mode:?} producer stops"
                );

                // Advance +10 ms to +205 ms (`> 200_000 us`): `LinkHealthState` is STILL `Healthy`
                // (`40 Hz` Pings active), yet `CommandMux` MUST have transitioned to `McuFailsafe(LevelDescent)`!
                tokio::time::sleep(Duration::from_millis(10)).await;
                tokio::task::yield_now().await;
                let health_205 = handle.latest_health();
                assert_eq!(health_205.state, LinkHealthState::Healthy);
                assert!(health_205.tx_pings_sent >= pings_at_producer_death + 7);
                assert_eq!(health_205.tx_commands_sent, cmds_at_producer_death);
                {
                    let now_mcu_us = compute_mcu_us(boot, true_mcu_offset_us);
                    let out_205 = mux_shared.lock().unwrap().step(now_mcu_us);
                    assert_eq!(
                        out_205.command,
                        MuxCommand::McuFailsafe(FailsafeAction::LevelDescent),
                        "dead {dead_mode:?} producer must reach McuFailsafe(LevelDescent) within <= 200 ms + step"
                    );
                }
            }

            let _ = mcu_stop_tx.send(true);
            let _ = handle.shutdown().await;
            mcu_peer.await.unwrap();
        }

        // 2. Exact `ClockSync` delayed-delivery & lock-edge freshness boundary through a launched
        //    `CommandMux` (`staged_age == 100_000`, `199_000`, `200_000`, and `225_000 us`):
        //    stage a `1.0 m/s` `TeleopVelocity` update at `stage_at_us` while MCU is silent, then answer
        //    the Ping at `first_pong_ms`. Under `scale_interval_upper_bound_us` (`100 ppm`), `199_000 us`
        //    (`199_020 <= 200_000`) delivers on lock while `200_000 us` (`200_020 > 200_000`) fails closed
        //    (`0` sent), and whenever delivered, `CommandMux` enters `McuFailsafe(LevelDescent)` by
        //    `stage_at_us + 200_001 us` in true MCU time.
        for (first_pong_ms, stage_at_us, expected_cmds_sent) in [
            (125_u64, 25_000_u64, 1_u64),
            (225_u64, 26_000_u64, 1_u64),
            (225_u64, 25_000_u64, 0_u64),
            (250_u64, 25_000_u64, 0_u64),
        ] {
            let boot = Instant::now();
            let true_mcu_offset_us: i64 = 1_000_000;
            let (comp_side, mcu_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

            // Prepare an armed, launched `CommandMux` (`has_launched() == true`) in `McuFailsafe(LevelDescent)`
            // prior to companion `t = 0` (`mcu = 1_000_000 us`).
            let mut init_mux =
                CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            init_mux.update_companion_command(
                100_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 100_000,
                    source_age_us: 0,
                    mode: CompanionMode::Disarmed,
                },
            );
            init_mux.update_companion_command(
                110_000,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 110_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            init_mux
                .request_network_arm(
                    120_000,
                    NetworkArmRequest {
                        seq: 1,
                        timestamp_us: 120_000,
                        clock_locked: true,
                        vehicle_stationary: true,
                    },
                )
                .unwrap();
            for step_idx in 0..6 {
                let ts = 130_000 + step_idx * 100_000;
                init_mux.update_companion_command(
                    ts,
                    CompanionCommand {
                        seq: 10 + step_idx as u32,
                        mcu_session_nonce: 1,
                        producer_mcu_us: ts,
                        source_age_us: 0,
                        mode: CompanionMode::AutonomousVelocity {
                            vx_m_s: 1.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                    },
                );
                let _ = init_mux.step(ts);
            }
            assert!(init_mux.has_launched());
            assert_eq!(
                init_mux.step(1_000_000).command,
                MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
            );
            let mux_shared = Arc::new(Mutex::new(init_mux));
            let mux_for_peer = Arc::clone(&mux_shared);

            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
            let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);

            let peer = tokio::spawn(async move {
                let mut ep = McuTrunkEndpoint::<8>::new();
                let mut rx_buf = [0u8; 128];
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                loop {
                    tokio::select! {
                        biased;
                        _ = mcu_stop_rx.changed() => break,
                        read_res = mcu_rx.read(&mut rx_buf) => {
                            let Ok(n) = read_res else { break; };
                            if n == 0 { break; }
                            let now_us = elapsed_us(boot);
                            if now_us < first_pong_ms * 1_000 {
                                // Deliver boot Hello one ping period before `first_pong_ms` so the
                                // boot session is identified without locking ClockSync early.
                                if ep.has_pending_hello()
                                    && now_us >= (first_pong_ms - 25) * 1_000
                                {
                                    let mcu_hello_us = compute_mcu_us(boot, true_mcu_offset_us);
                                    let hlen = ep
                                        .encode_hello(mcu_hello_us, &mut wire_buf)
                                        .unwrap()
                                        .len();
                                    mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
                                }
                                continue;
                            }
                            let mcu_now_us = compute_mcu_us(boot, true_mcu_offset_us);
                            let step = ep.ingest_rx_bytes(mcu_now_us, &rx_buf[..n]);
                            if let Some((cmd_rx_us, cmd)) = step.latest_command {
                                mux_for_peer
                                    .lock()
                                    .unwrap()
                                    .update_companion_command(cmd_rx_us, cmd);
                            }
                            while ep.has_pending_pong() {
                                let mcu_pong_us = compute_mcu_us(boot, true_mcu_offset_us);
                                let wire_len = ep
                                    .encode_next_pong(mcu_pong_us, &mut wire_buf)
                                    .unwrap()
                                    .unwrap()
                                    .len();
                                mcu_tx.write_all(&wire_buf[..wire_len]).await.unwrap();
                            }
                            if ep.has_pending_hello() {
                                let mcu_hello_us = compute_mcu_us(boot, true_mcu_offset_us);
                                let hlen = ep
                                    .encode_hello(mcu_hello_us, &mut wire_buf)
                                    .unwrap()
                                    .len();
                                mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
                            }
                        }
                    }
                }
            });

            tokio::time::sleep(Duration::from_micros(stage_at_us)).await;
            assert!(handle.set_command_mode(CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            }));
            tokio::time::sleep(Duration::from_micros(first_pong_ms * 1_000 - stage_at_us)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }

            let snap = handle.latest_health();
            assert!(snap.clock_locked);
            assert_eq!(
                snap.tx_commands_sent, expected_cmds_sent,
                "first_pong_ms={first_pong_ms}, stage_at_us={stage_at_us} expected tx_commands_sent={expected_cmds_sent}"
            );

            // Staging occurred at `stage_at_us` (`< t4 = first_pong_ms * 1_000`), so
            // `drift_guard = CLOCK_DRIFT_GUARD_US + skew_bound_us(first_pong_ms * 1_000 - stage_at_us)`.
            if expected_cmds_sent == 1 {
                let expected_guard_us =
                    25 + bbwire::skew_bound_us(first_pong_ms * 1_000 - stage_at_us);
                let true_expiry_mcu_us = 1_000_000 + stage_at_us + 200_000;
                let expected_expiry_mcu_us = true_expiry_mcu_us - expected_guard_us;
                {
                    let mut mux = mux_shared.lock().unwrap();
                    let at_expiry = mux.step(expected_expiry_mcu_us);
                    assert_eq!(
                        at_expiry.command,
                        MuxCommand::CompanionTeleop {
                            velocity: VelocitySetpoint {
                                vx_m_s: 1.0,
                                vy_m_s: 0.0,
                                vz_m_s: 0.0,
                                yaw_rate_rad_s: 0.0,
                            },
                            deadman_active: false,
                        },
                        "first_pong_ms={first_pong_ms}: must hold 1.0 m/s through conservative 200.000 ms bound"
                    );
                    for expired_t in [expected_expiry_mcu_us + 1, true_expiry_mcu_us + 1] {
                        let past_expiry = mux.step(expired_t);
                        assert_eq!(
                            past_expiry.command,
                            MuxCommand::McuFailsafe(FailsafeAction::LevelDescent),
                            "first_pong_ms={first_pong_ms}: must be in McuFailsafe(LevelDescent) at {expired_t}"
                        );
                    }
                }
            } else {
                let mcu_now_us = compute_mcu_us(boot, true_mcu_offset_us);
                assert_eq!(
                    mux_shared.lock().unwrap().step(mcu_now_us).command,
                    MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
                );
            }

            let _ = mcu_stop_tx.send(true);
            let _ = handle.shutdown().await;
            peer.await.unwrap();
        }

        // 3. Warm MCU reboot (`producer_age == 190_000 us > mcu_uptime == 10_000 us`):
        //    a pre-boot staged `HoldPosition` or `TeleopVelocity` (`t = 110 ms`) MUST NOT be clamped
        //    to `0` or emitted when `ClockSync` locks against a freshly rebooted MCU (`boot @ t = 290 ms`,
        //    `Ping/Pong @ t = 300 ms`), whereas a fresh post-boot producer update (`t = 305 ms`) transmits.
        for pre_boot_mode in [
            CompanionMode::HoldPosition,
            CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        ] {
            let boot = Instant::now();
            let mcu_reboot_comp_us = 290_000_u64;
            let (comp_side, mcu_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

            let mux_shared = Arc::new(Mutex::new(CommandMux::with_rc_policy(
                VehicleDomain::Quadcopter,
                RcPolicy::Optional,
            )));
            let mux_for_peer = Arc::clone(&mux_shared);

            let handle =
                spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
            let (mcu_stop_tx, mut mcu_stop_rx) = watch::channel(false);

            let peer = tokio::spawn(async move {
                let mut ep = McuTrunkEndpoint::<8>::new();
                let mut rx_buf = [0u8; 128];
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                let mcu_boot_hello_at = boot + Duration::from_micros(mcu_reboot_comp_us);
                let mut hello_sent = false;
                loop {
                    tokio::select! {
                        biased;
                        _ = mcu_stop_rx.changed() => break,
                        _ = tokio::time::sleep_until(mcu_boot_hello_at), if !hello_sent => {
                            hello_sent = true;
                            let hlen = ep.encode_hello(0, &mut wire_buf).unwrap().len();
                            mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
                        }
                        read_res = mcu_rx.read(&mut rx_buf) => {
                            let Ok(n) = read_res else { break; };
                            if n == 0 { break; }
                            let now_us = elapsed_us(boot);
                            if now_us < 300_000 {
                                continue;
                            }
                            let mcu_uptime_us = now_us - mcu_reboot_comp_us;
                            let step = ep.ingest_rx_bytes(mcu_uptime_us, &rx_buf[..n]);
                            if let Some((cmd_rx_us, cmd)) = step.latest_command {
                                mux_for_peer
                                    .lock()
                                    .unwrap()
                                    .update_companion_command(cmd_rx_us, cmd);
                            }
                            while ep.has_pending_pong() {
                                let mcu_pong_us = elapsed_us(boot) - mcu_reboot_comp_us;
                                let wire_len = ep
                                    .encode_next_pong(mcu_pong_us, &mut wire_buf)
                                    .unwrap()
                                    .unwrap()
                                    .len();
                                mcu_tx.write_all(&wire_buf[..wire_len]).await.unwrap();
                            }
                        }
                    }
                }
            });

            tokio::time::sleep(Duration::from_millis(110)).await;
            assert!(handle.set_command_mode(pre_boot_mode));

            // Advance to `t = 301 ms` (`1 ms` after `t = 300 ms` Ping/Pong lock where `mcu_uptime == 10_000 us`
            // and `staged_age == 190_000 us`): `ClockSync` is locked, yet pre-boot command was rejected!
            tokio::time::sleep(Duration::from_millis(191)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            let snap_pre = handle.latest_health();
            assert!(snap_pre.clock_locked);
            assert_eq!(snap_pre.offset_us, Some(-290_000));
            assert_eq!(
                snap_pre.tx_commands_sent, 0,
                "pre-boot {pre_boot_mode:?} (age 190 ms > MCU uptime 10 ms) must not be emitted"
            );
            assert_eq!(
                mux_shared.lock().unwrap().step(11_000).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            // Now stage a fresh post-boot update at `t = 305 ms` (`mcu_uptime == 15_000 us`): emitted cleanly!
            tokio::time::sleep(Duration::from_millis(4)).await;
            assert!(handle.set_command_mode(pre_boot_mode));
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert_eq!(handle.latest_health().tx_commands_sent, 1);

            let _ = mcu_stop_tx.send(true);
            let _ = handle.shutdown().await;
            peer.await.unwrap();
        }
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[test]
    fn encode_command_staged_preserves_producer_expiry_and_rejects_pre_boot_setpoints() {
        let teleop_one = CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let auto_one = CompanionMode::AutonomousVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };

        // 1. Exact guard boundaries on `encode_command_staged` & `encode_command_with_source`
        //    (including `producer_age > mcu_uptime` and `source_age > mcu_uptime` underflow checks).
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // MCU rebooted at companion t = 100_000 us (`offset_us == -100_000`):
            // Identify MCU boot via Hello, then Ping @ t1 = 110_000, t2 = 10_000, t3 = 10_000, t4 = 110_000 -> mcu_uptime = 10_000 us.
            let mcu_hello =
                encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(1)), &mut pong_buf).unwrap();
            core.ingest_rx_bytes(105_000, mcu_hello);
            let _ = core.encode_ping(110_000, &mut buf).unwrap();
            let pong = encode_mcu_frame(
                &McuFrame::Pong(PongFrame {
                    ping_seq: 1,
                    t1_companion_tx_us: 110_000,
                    t2_mcu_rx_us: 10_000,
                    t3_mcu_tx_us: 10_000,
                }),
                &mut pong_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(110_000, pong);
            assert_eq!(core.snapshot(110_000).offset_us, Some(-100_000));

            // Keep RX fresh through t = 310_000 us (`mcu_uptime = 210_000 us`).
            let telem = encode_mcu_frame(
                &McuFrame::Telemetry(sample_mcu_telemetry(
                    190_000,
                    ControlAuthority::McuFailsafe,
                    0,
                    0,
                )),
                &mut pong_buf,
            )
            .unwrap();
            core.ingest_rx_bytes(290_000, telem);

            // Ordering guards: `staged_at > now` or `source > staged_at` rejected; equal accepted.
            assert!(
                core.encode_command_staged(
                    110_000,
                    110_001,
                    110_000,
                    CompanionMode::HoldPosition,
                    &mut buf
                )
                .unwrap()
                .is_none()
            );
            assert!(
                core.encode_command_staged(
                    110_000,
                    110_000,
                    110_001,
                    CompanionMode::HoldPosition,
                    &mut buf
                )
                .unwrap()
                .is_none()
            );

            // Reboot boundary (`offset == -100_000`, `t3 - t4 == -100_000`, `t4 == 110_000`):
            // Near `100_026`, `|100_026 - 110_000| = 9_974 <= 10_000` -> `drift_guard = 25 + 1 = 26`
            // (`lower_offset == -100_026`):
            // Any command staged before `100_026` (`99_999` pre-boot or `100_025` within the `26 us`
            // oscillator-drift uncertainty window) MUST return `Ok(None)` across all modes, whereas
            // `staged_at == 100_026` encodes with `producer_mcu_us == 0`!
            for mode in [
                CompanionMode::Disarmed,
                CompanionMode::HoldPosition,
                auto_one,
                teleop_one,
            ] {
                for rejected_stage in [99_999_u64, 100_025] {
                    assert!(
                        core.encode_command_staged(
                            290_000,
                            rejected_stage,
                            rejected_stage,
                            mode,
                            &mut buf,
                        )
                        .unwrap()
                        .is_none(),
                        "staged_at={rejected_stage} (< lower-bound boot 100_026) must reject {mode:?}"
                    );
                }
                let exact_boot = core
                    .encode_command_staged(290_026, 100_026, 100_026, mode, &mut buf)
                    .unwrap()
                    .expect(
                        "staged_at == 100_026 (causal lower-bound boot) must encode with producer_mcu_us == 0",
                    );
                let CompanionFrame::Command(cmd) = decode_companion_frame(exact_boot).unwrap()
                else {
                    panic!("expected CompanionFrame::Command");
                };
                assert_eq!(cmd.producer_mcu_us, 0);
                assert_eq!(cmd.source_age_us, 0);
            }

            // Even when `staged_at == now_comp` (`encode_command_with_source`), non-teleop modes
            // (`Disarmed`, `HoldPosition`, `AutonomousVelocity`) MUST reject a pre-boot or drift-ambiguous
            // `source_companion_us` (`source <= 100_025`) AND reject skew-bounded `source_age > 200_000 us`!
            for non_teleop in [
                CompanionMode::Disarmed,
                CompanionMode::HoldPosition,
                auto_one,
            ] {
                for rejected_src in [99_999_u64, 100_025] {
                    assert!(
                        core.encode_command_with_source(
                            290_026,
                            rejected_src,
                            non_teleop,
                            &mut buf
                        )
                        .unwrap()
                        .is_none(),
                        "pre-boot/ambiguous source_companion_us={rejected_src} must be rejected for {non_teleop:?}"
                    );
                }
                // At `now_comp = 290_026, source = 100_026`:
                // `|290_026 - 110_000| = 180_026` -> `drift_guard = 25 + 19 = 44`,
                // `producer_mcu_us = 290_026 - 100_044 = 189_982`,
                // `source_age_us = scale_interval_upper_bound_us(190_000) = 190_019`.
                let exact_src_boot = core
                    .encode_command_with_source(290_026, 100_026, non_teleop, &mut buf)
                    .unwrap()
                    .expect("source_companion_us == 100_026 must encode cleanly");
                let CompanionFrame::Command(cmd) = decode_companion_frame(exact_src_boot).unwrap()
                else {
                    panic!("expected CompanionFrame::Command");
                };
                assert_eq!(cmd.producer_mcu_us, 189_982);
                assert_eq!(cmd.source_age_us, 190_019);

                // Exact skew-bounded `source_age == 200_000` (`raw_age == 199_980` at `300_006`)
                // vs `200_001` (`raw_age == 199_981` at `300_007`):
                assert!(
                    core.encode_command_with_source(300_006, 100_026, non_teleop, &mut buf)
                        .unwrap()
                        .is_some()
                );
                assert!(
                    core.encode_command_with_source(300_007, 100_026, non_teleop, &mut buf)
                        .unwrap()
                        .is_none()
                );
            }

            // Exact skew-bounded `producer_age == 200_000` (`raw == 199_980` at `300_006`)
            // vs `200_001` (`raw == 199_981` at `300_007`) on `encode_command_staged`:
            assert!(
                core.encode_command_staged(300_006, 100_026, 100_026, teleop_one, &mut buf)
                    .unwrap()
                    .is_some()
            );
            assert!(
                core.encode_command_staged(300_007, 100_026, 100_026, teleop_one, &mut buf)
                    .unwrap()
                    .is_none()
            );
        }

        // 2. Deterministic re-lock trace through `McuTrunkEndpoint` + launched `CommandMux`:
        //    stick origin `source = 25_000 us`, relay refresh `staged_at = 180_000 us`, delayed re-lock
        //    wire TX at `now = 230_000 us` (`offset = +1_000_000 us`, `|180_000 - 230_000| = 50_000`
        //    -> `drift_guard = 25 + 5 = 30`, `producer_mcu_us = 1_179_970`,
        //    `source_age_us = scale_interval_upper_bound_us(155_000) = 155_016`, `rx_mcu_us = 1_230_000`):
        //    - `1.0 m/s` holds through `1_324_954` (`144_984 + 155_016 == 300_000`)
        //    - `0.0 m/s` (`deadman_active == true`) holds from `1_324_955` (including `1_325_001` true
        //      `300.001 ms` stick age) through `1_379_970` (`200.000 ms` from `1_179_970`)
        //    - `McuFailsafe(LevelDescent)` triggers at `1_379_971` (and holds at `1_380_001` true
        //      `200.001 ms` from `staged_at`, NEVER slipping to `1_430_001` from re-lock TX!).
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Quadcopter, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Launch `mux` prior to companion `t = 0` (`mcu = 1_000_000`).
            mux.update_companion_command(
                100_000,
                CompanionCommand {
                    seq: 1,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 100_000,
                    source_age_us: 0,
                    mode: CompanionMode::Disarmed,
                },
            );
            mux.update_companion_command(
                110_000,
                CompanionCommand {
                    seq: 2,
                    mcu_session_nonce: 1,
                    producer_mcu_us: 110_000,
                    source_age_us: 0,
                    mode: CompanionMode::HoldPosition,
                },
            );
            mux.request_network_arm(
                120_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 120_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .unwrap();
            for i in 0..6 {
                let ts = 130_000 + i * 100_000;
                mux.update_companion_command(
                    ts,
                    CompanionCommand {
                        seq: 10 + i as u32,
                        mcu_session_nonce: 1,
                        producer_mcu_us: ts,
                        source_age_us: 0,
                        mode: auto_one,
                    },
                );
                let _ = mux.step(ts);
            }
            assert!(mux.has_launched());

            // Lock `ClockSync` at `t = 230_000` (`mcu = 1_230_000`, `offset = +1_000_000`).
            let hello = mcu_ep.encode_hello(1_230_000, &mut pong_buf).unwrap();
            core.ingest_rx_bytes(230_000, hello);
            let ping = core.encode_ping(230_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(1_230_000, ping);
            let pong = mcu_ep
                .encode_next_pong(1_230_000, &mut pong_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(230_000, pong);
            assert_eq!(core.snapshot(230_000).offset_us, Some(1_000_000));

            let cmd_wire = core
                .encode_command_staged(230_000, 180_000, 25_000, teleop_one, &mut wire_buf)
                .unwrap()
                .unwrap();
            let step = mcu_ep.ingest_rx_bytes(1_230_000, cmd_wire);
            let (rx_us, cmd) = step.latest_command.expect("command must decode on MCU");
            assert_eq!(cmd.producer_mcu_us, 1_179_970);
            assert_eq!(cmd.source_age_us, 155_016);
            mux.update_companion_command(rx_us, cmd);

            assert_eq!(
                mux.step(1_324_954).command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint {
                        vx_m_s: 1.0,
                        vy_m_s: 0.0,
                        vz_m_s: 0.0,
                        yaw_rate_rad_s: 0.0,
                    },
                    deadman_active: false,
                }
            );
            for clamped_t in [1_324_955_u64, 1_325_001, 1_379_970] {
                assert_eq!(
                    mux.step(clamped_t).command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint::ZERO,
                        deadman_active: true,
                    }
                );
            }
            for fs_t in [1_379_971_u64, 1_380_001] {
                assert_eq!(
                    mux.step(fs_t).command,
                    MuxCommand::McuFailsafe(FailsafeAction::LevelDescent)
                );
            }
        }
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn pre_reboot_retained_teleop_stick_clamps_at_exact_300ms_without_follow_up_packet() {
        let teleop_one = CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };

        // 1. Exact microsecond boundary trace through `CompanionTrunkCore` + `McuTrunkEndpoint` + `CommandMux`:
        //    - Stick captured at `source_comp = 10_000 us`
        //    - MCU warm-resets at `mcu_boot_comp = 295_000 us` (`offset = -295_000 us`, `t4 = 303_000 us`)
        //    - Companion relays once at `now_comp = staged_at_comp = 305_000 us` (`mcu_uptime = 10_000 us`,
        //      `drift_guard = 25 + 1 = 26 -> producer_mcu_us = 9_974 us`, `source_age_us = 295_030 us`)
        //      and NEVER transmits another command packet.
        //    - `CommandMux` emits `1.0 m/s` through `14_944 us`, clamps to `0.0 m/s` (`deadman_active == true`)
        //      at `14_945 us` AND at `15_001 us` (`300_001 us` true stick age), stays `CompanionTeleop`
        //      through `209_974 us`, and enters `McuFailsafe` at `209_975 us` AND `210_001 us`.
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Lock `ClockSync` after MCU warm reset (`mcu_boot = 295_000` -> at `comp = 303_000`, `mcu = 8_000`).
            let hello = mcu_ep.encode_hello(8_000, &mut pong_buf).unwrap();
            core.ingest_rx_bytes(303_000, hello);
            let ping = core.encode_ping(303_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(8_000, ping);
            let pong = mcu_ep
                .encode_next_pong(8_000, &mut pong_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(303_000, pong);
            assert_eq!(core.snapshot(303_000).offset_us, Some(-295_000));

            for (comp_t, mcu_t, mode) in [
                (303_500_u64, 8_500_u64, CompanionMode::Disarmed),
                (304_000_u64, 9_000_u64, CompanionMode::HoldPosition),
            ] {
                let w = core
                    .encode_command_staged(comp_t, comp_t, comp_t, mode, &mut wire_buf)
                    .unwrap()
                    .unwrap();
                let (rx_us, cmd) = mcu_ep
                    .ingest_rx_bytes(mcu_t, w)
                    .latest_command
                    .expect("setup command must decode");
                mux.update_companion_command(rx_us, cmd);
            }
            mux.request_network_arm(
                9_500,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 9_500,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .expect("headless arm after warm reset must succeed");

            let w_teleop = core
                .encode_command_staged(305_000, 305_000, 10_000, teleop_one, &mut wire_buf)
                .unwrap()
                .unwrap();
            let (rx_us, cmd) = mcu_ep
                .ingest_rx_bytes(10_000, w_teleop)
                .latest_command
                .expect("pre-reboot stick teleop frame must decode");
            assert_eq!(cmd.producer_mcu_us, 9_974);
            assert_eq!(cmd.source_age_us, 295_030);
            mux.update_companion_command(rx_us, cmd);

            for t in [10_000_u64, 14_944] {
                let out = mux.step(t);
                assert!(!out.teleop_deadman_active());
                assert_eq!(
                    out.command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint {
                            vx_m_s: 1.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                        deadman_active: false,
                    }
                );
            }
            for t in [14_945_u64, 15_001, 100_000, 209_974] {
                let out = mux.step(t);
                assert!(out.teleop_deadman_active());
                assert_eq!(
                    out.command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint::ZERO,
                        deadman_active: true,
                    }
                );
            }
            for fs_t in [209_975_u64, 210_001] {
                assert_eq!(
                    mux.step(fs_t).command,
                    MuxCommand::McuFailsafe(FailsafeAction::Disarm)
                );
            }
        }

        // 2. Full-duplex `spawn_companion_trunk_io` trace across an MCU warm reset where
        //    `set_command_mode_at(45_000, teleop_one)` stages a `~260 ms`-old pre-reboot stick
        //    sample once after re-lock and emits ZERO follow-up command frames.
        let boot = Instant::now();
        let stick_origin_comp_us: u64 = 45_000;
        // MCU warm-reset occurs at `boot + 295 ms` (`offset = -295_000 us`).
        let mcu_offset_us: i64 = -295_000;

        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

        let mux_shared = std::sync::Arc::new(std::sync::Mutex::new(CommandMux::with_rc_policy(
            VehicleDomain::Rover,
            RcPolicy::Optional,
        )));
        let mux_for_mcu = std::sync::Arc::clone(&mux_shared);
        let (stop_tx, mut stop_rx) = watch::channel(false);

        let mcu_task = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            ep.reseed_session_nonce(0x7788_99AA);
            let mut rx_buf = [0u8; 256];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut tick = tokio::time::interval(Duration::from_millis(4));
            tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

            loop {
                tokio::select! {
                    biased;
                    _ = stop_rx.changed() => break,
                    read_res = mcu_rx.read(&mut rx_buf) => {
                        let Ok(n) = read_res else { break; };
                        if n == 0 { break; }
                        if boot.elapsed() < Duration::from_millis(295) {
                            continue;
                        }
                        let rx_mcu_us = compute_mcu_us(boot, mcu_offset_us);
                        let step = ep.ingest_rx_bytes(rx_mcu_us, &rx_buf[..n]);
                        if let Some((cmd_rx_us, cmd)) = step.latest_command {
                            mux_for_mcu.lock().unwrap().update_companion_command(cmd_rx_us, cmd);
                        }
                        while ep.has_pending_pong() {
                            let tx_mcu_us = compute_mcu_us(boot, mcu_offset_us);
                            let len = ep.encode_next_pong(tx_mcu_us, &mut wire_buf).unwrap().unwrap().len();
                            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                        }
                    }
                    _ = tick.tick() => {
                        if boot.elapsed() < Duration::from_millis(295) {
                            continue;
                        }
                        let tx_mcu_us = compute_mcu_us(boot, mcu_offset_us);
                        let active = mux_for_mcu.lock().unwrap().step(tx_mcu_us).authority();
                        let telem = sample_mcu_telemetry(tx_mcu_us, active, ep.crc_error_count(), ep.schema_mismatch_count());
                        if let (Some(slice), _) = ep.encode_next_outbound(tx_mcu_us, Some(telem), &mut wire_buf).unwrap() {
                            let len = slice.len();
                            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                        }
                    }
                }
            }
        });

        while boot.elapsed() < Duration::from_millis(300) {
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        for _ in 0..30 {
            if handle.latest_health().clock_locked {
                break;
            }
            tokio::time::advance(Duration::from_millis(1)).await;
            tokio::task::yield_now().await;
        }
        assert!(handle.latest_health().clock_locked);

        // Stage `stick_origin_comp_us = 45_000` once right after re-lock and never refresh again.
        assert!(handle.set_command_mode_at(stick_origin_comp_us, teleop_one));
        for _ in 0..5 {
            tokio::time::advance(Duration::from_millis(1)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().tx_commands_sent, 1);

        // At `boot + 335 ms` (`290 ms` stick age <= `300 ms`): `1.0 m/s`, `!deadman_active`.
        while boot.elapsed() < Duration::from_millis(335) {
            tokio::time::advance(Duration::from_millis(1)).await;
            tokio::task::yield_now().await;
        }
        {
            let mcu_now = compute_mcu_us(boot, mcu_offset_us);
            let out = mux_shared.lock().unwrap().step(mcu_now);
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            assert!(!out.teleop_deadman_active());
        }

        // At `boot + 350 ms` (`305 ms` stick age > `300 ms`, `< 50 ms` relay age <= `200 ms`, STILL `tx_commands_sent == 1`):
        // single retained frame clamps to `VelocitySetpoint::ZERO` (`deadman_active == true`)!
        while boot.elapsed() < Duration::from_millis(350) {
            tokio::time::advance(Duration::from_millis(1)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().tx_commands_sent, 1);
        {
            let mcu_now = compute_mcu_us(boot, mcu_offset_us);
            let out = mux_shared.lock().unwrap().step(mcu_now);
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            assert!(out.teleop_deadman_active());
            assert_eq!(
                out.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint::ZERO,
                    deadman_active: true,
                }
            );
        }

        // Past `200 ms` from staging (`boot + 540 ms`): enters `McuFailsafe` while `LinkHealthState` stays `Healthy`.
        while boot.elapsed() < Duration::from_millis(540) {
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);
        assert_eq!(handle.latest_health().tx_commands_sent, 1);
        {
            let mcu_now = compute_mcu_us(boot, mcu_offset_us);
            assert_eq!(
                mux_shared.lock().unwrap().step(mcu_now).authority(),
                ControlAuthority::McuFailsafe
            );
        }

        let _ = handle.shutdown().await;
        let _ = stop_tx.send(true);
        let _ = mcu_task.await;
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn legacy_wire_v2_and_v3_peers_fail_closed_on_async_companion_trunk() {
        const fn test_crc32c(bytes: &[u8]) -> u32 {
            let mut crc: u32 = 0xFFFF_FFFF;
            let mut i = 0usize;
            while i < bytes.len() {
                crc ^= bytes[i] as u32;
                let mut bit = 0;
                while bit < 8 {
                    let mask = (crc & 1).wrapping_neg();
                    crc = (crc >> 1) ^ (0x82F6_3B78 & mask);
                    bit += 1;
                }
                i += 1;
            }
            !crc
        }

        fn encode_legacy_mcu_frame(
            wire_version: u8,
            direction: u8,
            schema_hash: u32,
            postcard_payload: &[u8],
            out: &mut [u8],
        ) -> usize {
            let mut unstuffed = [0u8; MAX_WIRE_FRAME_LEN];
            unstuffed[0] = wire_version;
            unstuffed[1] = direction;
            unstuffed[2..6].copy_from_slice(&schema_hash.to_le_bytes());
            let payload_end = 6 + postcard_payload.len();
            unstuffed[6..payload_end].copy_from_slice(postcard_payload);
            let crc = test_crc32c(&unstuffed[..payload_end]);
            let total = payload_end + 4;
            unstuffed[payload_end..total].copy_from_slice(&crc.to_le_bytes());

            let mut write_idx = 1usize;
            let mut code_idx = 0usize;
            let mut code = 1u8;
            for (idx, &b) in unstuffed[..total].iter().enumerate() {
                if b == 0 {
                    out[code_idx] = code;
                    code = 1;
                    code_idx = write_idx;
                    write_idx += 1;
                } else {
                    out[write_idx] = b;
                    write_idx += 1;
                    code += 1;
                    if code == 0xFF && idx + 1 < total {
                        out[code_idx] = code;
                        code = 1;
                        code_idx = write_idx;
                        write_idx += 1;
                    }
                }
            }
            out[code_idx] = code;
            out[write_idx] = 0x00;
            write_idx + 1
        }

        let (comp_side, mut legacy_mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

        assert!(handle.set_command_mode(CompanionMode::HoldPosition));

        let mut frame_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut drain_buf = [0u8; 256];
        for (idx, (ver, dir, hash)) in [
            (2u8, 0x5Au8, 0xa64a_ee57u32),
            (2u8, 0x5Au8, 0xa64a_ee57u32),
            (3u8, WireDirection::McuToCompanion.as_byte(), 0x0181_faa8u32),
            (3u8, WireDirection::McuToCompanion.as_byte(), 0x0181_faa8u32),
            (4u8, WireDirection::McuToCompanion.as_byte(), 0x1895_2364u32),
            (4u8, WireDirection::McuToCompanion.as_byte(), 0x1895_2364u32),
        ]
        .into_iter()
        .enumerate()
        {
            let seq = (idx + 1) as u8;
            let len = encode_legacy_mcu_frame(
                ver,
                dir,
                hash,
                &[0x01, seq, 0x10, 0x20, 0x30],
                &mut frame_buf,
            );
            legacy_mcu_side.write_all(&frame_buf[..len]).await.unwrap();
            tokio::time::advance(Duration::from_millis(10)).await;
            tokio::task::yield_now().await;
            let _ = legacy_mcu_side.read(&mut drain_buf).await;
        }

        let h = handle.latest_health();
        assert_eq!(h.rx_schema_mismatches, 6);
        assert_eq!(h.rx_decode_errors, 0);
        assert!(!h.clock_locked);
        assert_ne!(h.state, LinkHealthState::Healthy);
        assert_eq!(h.tx_commands_sent, 0);

        drop(legacy_mcu_side);
        let _ = handle.shutdown().await;
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn asymmetric_ping_pong_delay_preserves_physical_time_deadman_failsafe_and_pre_boot_rejection()
     {
        let teleop_one = CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        let auto_one = CompanionMode::AutonomousVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };

        // 1. Exact asymmetric forward `Ping` delay trace (`d_fwd = 4_200 us`, `turnaround = 100 us`,
        //    `d_rev = 200 us`, `rtt = 4_400 us <= 5_000 us`) with MCU boot at `295_000 us`
        //    (`true_offset = -295_000 us`, midpoint `offset_us = -293_000 us`,
        //    `sample_min = t3 - t4 = -295_200 us`, `lower_offset = -295_225 us`):
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // `Ping` at `t1 = 295_000`, arrives at MCU `t2 = 4_200`, `Pong` at `t3 = 4_300`,
            // arrives at companion `t4 = 299_500`.
            let hello = mcu_ep.encode_hello(4_200, &mut pong_buf).unwrap();
            core.ingest_rx_bytes(299_500, hello);
            let ping = core.encode_ping(295_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(4_200, ping);
            let pong = mcu_ep
                .encode_next_pong(4_300, &mut pong_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(299_500, pong);

            // Diagnostic midpoint offset remains `-293_000` (`+2_000 us` optimistic), while causal
            // lower-bound translation enforces `offset <= -295_225`.
            let snap = core.snapshot(299_500);
            assert!(snap.clock_locked);
            assert_eq!(snap.offset_us, Some(-293_000));
            assert_eq!(snap.last_rtt_us, Some(4_400));

            // Pre-boot commands (`294_000 us`, `1 ms` before MCU boot) and drift-ambiguous
            // commands (`295_225 us`) MUST fail closed (`Ok(None)`), including a post-boot
            // `staged_at = 305_000` wrapping a pre-boot `source = 294_000` (`HoldPosition`).
            for pre_boot_t in [294_000_u64, 295_225] {
                for mode in [
                    CompanionMode::Disarmed,
                    CompanionMode::HoldPosition,
                    auto_one,
                    teleop_one,
                ] {
                    assert!(
                        core.encode_command_staged(
                            300_000,
                            pre_boot_t,
                            pre_boot_t,
                            mode,
                            &mut wire_buf
                        )
                        .unwrap()
                        .is_none(),
                        "command staged at {pre_boot_t} for {mode:?} must fail closed"
                    );
                }
            }
            for mode in [
                CompanionMode::Disarmed,
                CompanionMode::HoldPosition,
                auto_one,
            ] {
                assert!(
                    core.encode_command_staged(305_000, 305_000, 294_000, mode, &mut wire_buf)
                        .unwrap()
                        .is_none(),
                    "pre-boot source_companion_us = 294_000 for {mode:?} must fail closed"
                );
            }
            assert_eq!(core.next_cmd_seq, 0);

            // Arm Rover `CommandMux` after valid post-boot `Disarmed` -> `HoldPosition`.
            for (comp_t, mcu_t, mode) in [
                (300_000_u64, 5_200_u64, CompanionMode::Disarmed),
                (301_000_u64, 6_200_u64, CompanionMode::HoldPosition),
            ] {
                let w = core
                    .encode_command_staged(comp_t, comp_t, comp_t, mode, &mut wire_buf)
                    .unwrap()
                    .unwrap();
                let (rx_us, cmd) = mcu_ep
                    .ingest_rx_bytes(mcu_t, w)
                    .latest_command
                    .expect("post-boot setup command must decode");
                mux.update_companion_command(rx_us, cmd);
            }
            mux.request_network_arm(
                7_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 7_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .expect("headless arm must succeed");

            // Stage a `295 ms`-old pre-reboot stick (`source = 10_000 us`) at `305_000 us`
            // (true MCU uptime `10_000 us`), delivered at `rx_us = 12_200 us` (`2.2 ms` TX delay),
            // with ZERO follow-up command frames:
            // `span_from_t4 = 305_000 - 299_500 = 5_500 -> guard = 26 -> producer_mcu_us = 9_774`,
            // `source_age_us = scale_interval_upper_bound_us(295_000) = 295_030`.
            let w_teleop = core
                .encode_command_staged(305_000, 305_000, 10_000, teleop_one, &mut wire_buf)
                .unwrap()
                .unwrap();
            let (rx_us, cmd) = mcu_ep
                .ingest_rx_bytes(12_200, w_teleop)
                .latest_command
                .expect("teleop command must decode");
            assert_eq!(cmd.producer_mcu_us, 9_774);
            assert_eq!(cmd.source_age_us, 295_030);
            mux.update_companion_command(rx_us, cmd);

            // Active `1.0 m/s` holds from `rx_us = 12_200` through `14_744` (`<= 300_000 us` lower-bound stick age).
            for t in [12_200_u64, 14_744] {
                let out = mux.step(t);
                assert!(!out.teleop_deadman_active());
                assert_eq!(
                    out.command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint {
                            vx_m_s: 1.0,
                            vy_m_s: 0.0,
                            vz_m_s: 0.0,
                            yaw_rate_rad_s: 0.0,
                        },
                        deadman_active: false,
                    }
                );
            }

            // Clamps to `0.0 m/s` (`deadman_active == true`) at `14_745` AND at `15_001`
            // (`true physical stick age == 300_001 us`!), holding `CompanionTeleop` through `209_774`.
            for t in [14_745_u64, 15_001, 17_000, 209_774] {
                let out = mux.step(t);
                assert!(
                    out.teleop_deadman_active(),
                    "deadman must clamp at mcu_t = {t}"
                );
                assert_eq!(
                    out.command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint::ZERO,
                        deadman_active: true,
                    }
                );
            }

            // Enters `McuFailsafe(Disarm)` at `209_775`, `210_001` (`true physical producer age == 200_001 us`),
            // and `211_000`.
            for fs_t in [209_775_u64, 210_001, 211_000] {
                assert_eq!(
                    mux.step(fs_t).command,
                    MuxCommand::McuFailsafe(FailsafeAction::Disarm),
                    "failsafe must trigger at mcu_t = {fs_t}"
                );
            }
        }

        // 2. Differential crystal drift (`+80 ppm` companion fast over `250 ms` => `20 us` skew)
        //    and reverse asymmetry (`d_fwd = 100 us, d_rev = 4_300 us`): independent physical-time
        //    oracle checks `CLOCK_DRIFT_GUARD_US + skew_bound_us(250_000) = 50` prevents overrun.
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Establish initial MCU `Hello` session, then zero-delay `Ping`/`Pong` at
            // `comp = 295_000, mcu = 1_000` (`offset = -294_000`).
            let (Some(hello_wire), _) = mcu_ep
                .encode_next_outbound(1_000, None, &mut pong_buf)
                .unwrap()
            else {
                panic!("initial Hello must encode");
            };
            core.ingest_rx_bytes(295_000, hello_wire);

            let ping = core.encode_ping(295_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(1_000, ping);
            let pong = mcu_ep
                .encode_next_pong(1_000, &mut pong_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(295_000, pong);

            for (comp_t, mcu_t, mode) in [
                (300_000_u64, 6_000_u64, CompanionMode::Disarmed),
                (301_000_u64, 7_000_u64, CompanionMode::HoldPosition),
            ] {
                let w = core
                    .encode_command_staged(comp_t, comp_t, comp_t, mode, &mut wire_buf)
                    .unwrap()
                    .unwrap();
                let (rx_us, cmd) = mcu_ep.ingest_rx_bytes(mcu_t, w).latest_command.unwrap();
                mux.update_companion_command(rx_us, cmd);
            }
            mux.request_network_arm(
                8_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 8_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .unwrap();

            // MCU telemetry keeps RX liveness fresh at `comp = 450_000` while `Pong` is unrefreshed,
            // and `250 ms` after lock (`comp = 545_000`) companion crystal gained `+20 us`
            // relative to MCU (`true_mcu = 1_000 + 249_980 = 250_980 us`).
            // With `drift_guard = 25 + skew_bound_us(250_000) = 50`,
            // `producer_mcu_us = 545_000 - 294_050 = 250_950 <= 250_980`.
            let (Some(telem_wire), _) = mcu_ep
                .encode_next_outbound(
                    155_988,
                    Some(sample_mcu_telemetry(
                        155_988,
                        ControlAuthority::CompanionAutonomous,
                        0,
                        0,
                    )),
                    &mut pong_buf,
                )
                .unwrap()
            else {
                panic!("telemetry must encode");
            };
            assert!(core.ingest_rx_bytes(450_000, telem_wire).is_some());

            let w_hold = core
                .encode_command_staged(
                    545_000,
                    545_000,
                    545_000,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                )
                .unwrap()
                .unwrap();
            let (rx_us, cmd) = mcu_ep
                .ingest_rx_bytes(250_980, w_hold)
                .latest_command
                .unwrap();
            assert_eq!(cmd.producer_mcu_us, 250_950);
            mux.update_companion_command(rx_us, cmd);
            // Exact physical `200_001 us` later on MCU (`250_980 + 200_001 = 450_981 us`): MUST already be in `McuFailsafe`!
            assert_eq!(
                mux.step(450_981).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            // Reverse asymmetry (`d_fwd = 100 us, turnaround = 100 us, d_rev = 4_300 us`):
            // `Ping` at `550_000` -> `t2 = 256_100, t3 = 256_200, t4 = 554_500`:
            // `sample_min = 256_200 - 554_500 = -298_300`, `raw_offset = (-293_900 - 298_300)/2 = -296_100`,
            // slewed `offset_us = -294_500`, `span_from_t4 = 5_500 -> guard = 26 -> lower = -298_326`.
            let ping2 = core.encode_ping(550_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(256_100, ping2);
            let pong2 = mcu_ep
                .encode_next_pong(256_200, &mut pong_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(554_500, pong2);
            assert_eq!(core.snapshot(554_500).offset_us, Some(-294_500));
            let w_rev = core
                .encode_command_staged(
                    560_000,
                    560_000,
                    560_000,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                )
                .unwrap()
                .unwrap();
            let (_, cmd_rev) = mcu_ep
                .ingest_rx_bytes(266_000, w_rev)
                .latest_command
                .unwrap();
            assert_eq!(cmd_rev.producer_mcu_us, 560_000 - 298_326);
        }

        // 3. Full-duplex `spawn_companion_trunk_io` async channel with `4.2 ms` forward `Ping`
        //    delay across an MCU warm reset at `295 ms`.
        let boot = Instant::now();
        let mcu_offset_us: i64 = -295_000;
        let stick_origin_comp_us: u64 = 10_000;

        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
        let mux_shared = std::sync::Arc::new(std::sync::Mutex::new(CommandMux::with_rc_policy(
            VehicleDomain::Rover,
            RcPolicy::Optional,
        )));
        let mux_for_mcu = std::sync::Arc::clone(&mux_shared);
        let (stop_tx, mut stop_rx) = watch::channel(false);

        let mcu_task = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            ep.reseed_session_nonce(0xCC55_AA11);
            let mut rx_buf = [0u8; 256];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut tick = tokio::time::interval(Duration::from_millis(4));
            tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

            loop {
                tokio::select! {
                    biased;
                    _ = stop_rx.changed() => break,
                    read_res = mcu_rx.read(&mut rx_buf) => {
                        let Ok(n) = read_res else { break; };
                        if n == 0 { break; }
                        let chunk = rx_buf[..n].to_vec();
                        // Inject `4.2 ms` forward wire/FIFO delay (`d_fwd = 4_200 us`, `d_rev ~ 0 us`).
                        tokio::time::sleep(Duration::from_micros(4_200)).await;
                        if boot.elapsed() < Duration::from_millis(295) {
                            continue;
                        }
                        let rx_mcu_us = compute_mcu_us(boot, mcu_offset_us);
                        let step = ep.ingest_rx_bytes(rx_mcu_us, &chunk);
                        if let Some((cmd_rx_us, cmd)) = step.latest_command {
                            mux_for_mcu.lock().unwrap().update_companion_command(cmd_rx_us, cmd);
                        }
                        while ep.has_pending_pong() {
                            let tx_mcu_us = compute_mcu_us(boot, mcu_offset_us);
                            let len = ep.encode_next_pong(tx_mcu_us, &mut wire_buf).unwrap().unwrap().len();
                            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                        }
                    }
                    _ = tick.tick() => {
                        if boot.elapsed() < Duration::from_millis(295) {
                            continue;
                        }
                        let tx_mcu_us = compute_mcu_us(boot, mcu_offset_us);
                        let active = mux_for_mcu.lock().unwrap().step(tx_mcu_us).authority();
                        let telem = sample_mcu_telemetry(tx_mcu_us, active, ep.crc_error_count(), ep.schema_mismatch_count());
                        if let (Some(slice), _) = ep.encode_next_outbound(tx_mcu_us, Some(telem), &mut wire_buf).unwrap() {
                            let len = slice.len();
                            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                        }
                    }
                }
            }
        });

        while boot.elapsed() < Duration::from_millis(300) {
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        for _ in 0..35 {
            if handle.latest_health().clock_locked {
                break;
            }
            tokio::time::advance(Duration::from_millis(1)).await;
            tokio::task::yield_now().await;
        }
        assert!(handle.latest_health().clock_locked);

        // Stage `stick_origin_comp_us = 10_000` once right after asymmetric lock (`~305 ms` -> `~295 ms` stick age).
        assert!(handle.set_command_mode_at(stick_origin_comp_us, teleop_one));
        for _ in 0..8 {
            tokio::time::advance(Duration::from_millis(1)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().tx_commands_sent, 1);

        // At `boot + 310_001 us` (`stick_origin = 10_000 us` + `300_001 us` = exact `300.001 ms` stick age):
        // deadman MUST already clamp velocity to zero even under `4.2 ms` forward `Ping` delay!
        while boot.elapsed() < Duration::from_micros(310_001) {
            tokio::time::advance(Duration::from_micros(100)).await;
            tokio::task::yield_now().await;
        }
        {
            let mcu_now = compute_mcu_us(boot, mcu_offset_us);
            let out = mux_shared.lock().unwrap().step(mcu_now);
            assert_eq!(out.authority(), ControlAuthority::CompanionTeleop);
            assert!(out.teleop_deadman_active());
        }

        // At `boot + 510 ms` (`> 200 ms` after staging): `McuFailsafe` active while `LinkHealthState::Healthy`.
        while boot.elapsed() < Duration::from_millis(510) {
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);
        {
            let mcu_now = compute_mcu_us(boot, mcu_offset_us);
            assert_eq!(
                mux_shared.lock().unwrap().step(mcu_now).authority(),
                ControlAuthority::McuFailsafe
            );
        }

        let _ = handle.shutdown().await;
        let _ = stop_tx.send(true);
        let _ = mcu_task.await;
    }

    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn sustained_rejected_pongs_and_bidirectional_crystal_skew_preserve_deadlines_and_recover()
     {
        let teleop_one = CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };

        // 1. Sustained `40 Hz` RTT-rejected `Pong`s (`rtt = 6_200 us > 5_000 us`) + `250 Hz`
        //    `McuTelemetry` under `+80 ppm` companion fast skew (`25_002` companion ticks per
        //    `25_000` true MCU microseconds):
        //    - Within `<= 1_000_000 us` (`975 ms`, `+78 us` crystal gain): `100 ppm` scaling holds
        //      causal lower-bound `producer_mcu_us <= true_mcu_stage_us`, clamping `300_001 us`
        //      stick age and entering `McuFailsafe` by `200_001 us` despite `3_500 us` transit.
        //    - Past `1_000_000 us` (`1_000_001 us` through `30 s`, `+2_400 us` crystal gain):
        //      `ClockSync` lock expires to `LinkHealthState::Syncing` (`clock_locked == false`),
        //      `encode_command_staged` returns `Ok(None)`, and `CommandMux` stays in `McuFailsafe`.
        //    - Upon a fresh valid `200 us`-RTT `Pong` at `30.025 s`, `ClockSync` re-locks on the
        //      new offset, `clock_lock_epoch` increments, and commands resume cleanly.
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Initial `Hello` + symmetric `200 us` RTT `Ping`/`Pong` at
            // `t1 = 1_000_000, t2 = 1_000_100, t3 = 1_000_100, t4 = 1_000_200`.
            let (Some(hello_wire), _) = mcu_ep
                .encode_next_outbound(1_000_000, None, &mut mcu_buf)
                .unwrap()
            else {
                panic!("initial Hello must encode");
            };
            core.ingest_rx_bytes(1_000_000, hello_wire);

            let ping0 = core.encode_ping(1_000_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(1_000_100, ping0);
            let pong0 = mcu_ep
                .encode_next_pong(1_000_100, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(1_000_200, pong0);
            assert_eq!(core.clock_lock_epoch(), 1);
            assert_eq!(core.snapshot(1_000_200).state, LinkHealthState::Healthy);

            for (comp_t, mcu_t, mode) in [
                (1_002_000_u64, 1_002_000_u64, CompanionMode::Disarmed),
                (1_003_000_u64, 1_003_000_u64, CompanionMode::HoldPosition),
            ] {
                let w = core
                    .encode_command_staged(comp_t, comp_t, comp_t, mode, &mut wire_buf)
                    .unwrap()
                    .unwrap();
                let (rx_us, cmd) = mcu_ep.ingest_rx_bytes(mcu_t, w).latest_command.unwrap();
                mux.update_companion_command(rx_us, cmd);
            }
            mux.request_network_arm(
                1_004_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 1_004_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .unwrap();

            // Feed `39` steps (`975 ms` true MCU time, `975_078 us` companion time at `+80 ppm`)
            // of `6_200 us`-RTT rejected `Pong`s + fresh `McuTelemetry`.
            for step_idx in 1..=39_u64 {
                let mcu_step_us = 1_000_200 + step_idx * 25_000;
                let comp_step_us = 1_000_200 + step_idx * 25_002;
                let ping_t1 = comp_step_us - 6_200;
                let ping_w = core.encode_ping(ping_t1, &mut wire_buf).unwrap();
                let _ = mcu_ep.ingest_rx_bytes(mcu_step_us - 3_100, ping_w);
                let pong_w = mcu_ep
                    .encode_next_pong(mcu_step_us - 3_100, &mut mcu_buf)
                    .unwrap()
                    .unwrap();
                core.ingest_rx_bytes(comp_step_us, pong_w);

                let (Some(telem_w), _) = mcu_ep
                    .encode_next_outbound(
                        mcu_step_us,
                        Some(sample_mcu_telemetry(
                            mcu_step_us,
                            ControlAuthority::CompanionAutonomous,
                            0,
                            0,
                        )),
                        &mut mcu_buf,
                    )
                    .unwrap()
                else {
                    panic!("telemetry must encode");
                };
                assert!(core.ingest_rx_bytes(comp_step_us, telem_w).is_some());
            }

            // At `975 ms` (`comp = 1_975_278`, `true_mcu = 1_975_200`, `+78 us` companion gain):
            // still within `<= 1_000_000 us` accepted-`Pong` age; `39` `Pong`s were rejected.
            let snap_975 = core.snapshot(1_975_278);
            assert_eq!(snap_975.state, LinkHealthState::Healthy);
            assert!(snap_975.clock_locked);
            assert_eq!(snap_975.valid_clock_samples, 1);
            assert_eq!(snap_975.rejected_clock_samples, 39);

            // Stage a `295_000 us`-true-age stick (`295_024` companion ticks -> `source = 1_680_254`)
            // at `comp = 1_975_278` (`true_mcu = 1_975_200`), arriving `3_500 us` later at
            // `rx_mcu = 1_978_700`.
            let w_975 = core
                .encode_command_staged(1_975_278, 1_975_278, 1_680_254, teleop_one, &mut wire_buf)
                .unwrap()
                .expect("command within 1 s sync window must encode");
            let (rx_us, cmd_975) = mcu_ep
                .ingest_rx_bytes(1_978_700, w_975)
                .latest_command
                .unwrap();
            // `drift_guard = 25 + skew_bound_us(975_078) = 123` -> `producer_mcu_us = 1_975_055 <= 1_975_200`!
            assert_eq!(cmd_975.producer_mcu_us, 1_975_055);
            assert_eq!(cmd_975.source_age_us, 295_054);
            mux.update_companion_command(rx_us, cmd_975);

            // Active `1.0 m/s` at arrival (`1_978_700`), clamped at `true_stick_age == 300_001 us`
            // (`1_680_200 + 300_001 = 1_980_201`), and in `McuFailsafe` by `true_producer_age == 200_001 us`
            // (`1_975_200 + 200_001 = 2_175_201`).
            assert!(!mux.step(1_978_700).teleop_deadman_active());
            let clamped_975 = mux.step(1_980_201);
            assert!(clamped_975.teleop_deadman_active());
            assert_eq!(
                clamped_975.command,
                MuxCommand::CompanionTeleop {
                    velocity: VelocitySetpoint::ZERO,
                    deadman_active: true,
                }
            );
            assert_eq!(
                mux.step(2_175_201).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            // Exact `1_000_000 us` vs `1_000_001 us` accepted-`Pong` age boundary while RX telemetry is fresh:
            let (Some(telem_1s), _) = mcu_ep
                .encode_next_outbound(
                    1_999_920,
                    Some(sample_mcu_telemetry(
                        1_999_920,
                        ControlAuthority::CompanionTeleop,
                        0,
                        0,
                    )),
                    &mut mcu_buf,
                )
                .unwrap()
            else {
                panic!("telemetry at 1s must encode");
            };
            assert!(core.ingest_rx_bytes(2_000_000, telem_1s).is_some());
            assert_eq!(core.snapshot(2_000_200).state, LinkHealthState::Healthy);
            assert!(core.snapshot(2_000_200).clock_locked);
            assert!(
                core.encode_command_staged(
                    2_000_200,
                    2_000_200,
                    2_000_200,
                    CompanionMode::HoldPosition,
                    &mut wire_buf
                )
                .unwrap()
                .is_some(),
                "exact 1_000_000 us accepted-Pong age must remain locked"
            );

            // Read-only `snapshot` at `2_000_201` (`last_accepted_t4 + 1_000_001`) transitions
            // immediately to `Syncing` (`clock_locked == false`, `offset_us == None`, `last_rtt_us == None`)
            // BEFORE any mutating call at `>= 2_000_201`, and `encode_command_staged` fails closed (`Ok(None)`).
            let snap_expired = core.snapshot(2_000_201);
            assert_eq!(snap_expired.state, LinkHealthState::Syncing);
            assert!(!snap_expired.clock_locked);
            assert_eq!(snap_expired.offset_us, None);
            assert_eq!(snap_expired.last_rtt_us, None);
            assert!(
                core.encode_command_staged(
                    2_000_201,
                    2_000_201,
                    2_000_201,
                    teleop_one,
                    &mut wire_buf
                )
                .unwrap()
                .is_none()
            );

            // Continue feeding `6_200 us`-RTT rejected `Pong`s + fresh `McuTelemetry` out to `30 s`
            // (`step 40..=1_200`, `+2_400 us` total companion drift at `comp = 31_002_600`, `true_mcu = 31_000_200`):
            for step_idx in 40..=1_200_u64 {
                let mcu_step_us = 1_000_200 + step_idx * 25_000;
                let comp_step_us = 1_000_200 + step_idx * 25_002;
                let ping_w = core
                    .encode_ping(comp_step_us - 6_200, &mut wire_buf)
                    .unwrap();
                let _ = mcu_ep.ingest_rx_bytes(mcu_step_us - 3_100, ping_w);
                let pong_w = mcu_ep
                    .encode_next_pong(mcu_step_us - 3_100, &mut mcu_buf)
                    .unwrap()
                    .unwrap();
                core.ingest_rx_bytes(comp_step_us, pong_w);

                let sample_t =
                    sample_mcu_telemetry(mcu_step_us, ControlAuthority::McuFailsafe, 0, 0);
                let mut got_telem = false;
                for _ in 0..2 {
                    let (Some(out_w), consumed) = mcu_ep
                        .encode_next_outbound(mcu_step_us, Some(sample_t), &mut mcu_buf)
                        .unwrap()
                    else {
                        break;
                    };
                    if core.ingest_rx_bytes(comp_step_us, out_w).is_some() {
                        got_telem = true;
                    }
                    if consumed {
                        break;
                    }
                }
                assert!(got_telem);
            }

            let snap_30s = core.snapshot(31_002_600);
            assert_eq!(snap_30s.state, LinkHealthState::Syncing);
            assert!(!snap_30s.clock_locked);
            assert_eq!(snap_30s.rejected_clock_samples, 1_200);
            assert!(
                core.encode_command_staged(
                    31_002_600,
                    31_002_600,
                    31_002_600,
                    teleop_one,
                    &mut wire_buf
                )
                .unwrap()
                .is_none(),
                "30 s sustained rejected-Pong state must refuse command emission"
            );
            assert_eq!(
                mux.step(31_000_200).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            // Next valid `200 us`-RTT `Pong` at `30.025 s` (`t1 = 31_027_402, t2 = 31_025_100,
            // t3 = 31_025_100, t4 = 31_027_602`) re-locks cleanly onto `-2_402` without multi-second
            // slew lag and increments `clock_lock_epoch` (`1 -> 2`).
            let ping_rec = core.encode_ping(31_027_402, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(31_025_100, ping_rec);
            let pong_rec = mcu_ep
                .encode_next_pong(31_025_100, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(31_027_602, pong_rec);
            assert_eq!(core.clock_lock_epoch(), 2);
            let snap_rec = core.snapshot(31_027_602);
            assert_eq!(snap_rec.state, LinkHealthState::Healthy);
            assert!(snap_rec.clock_locked);
            assert_eq!(snap_rec.offset_us, Some(-2_402));
            assert_eq!(snap_rec.last_rtt_us, Some(200));

            let w_rec = core
                .encode_command_staged(
                    31_027_602,
                    31_027_602,
                    31_027_602,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                )
                .unwrap()
                .expect("command must encode immediately after Pong recovery");
            let (_, cmd_rec) = mcu_ep
                .ingest_rx_bytes(31_025_300, w_rec)
                .latest_command
                .unwrap();
            assert!(cmd_rec.producer_mcu_us <= 31_025_200);
        }

        // 2. Bidirectional oscillator skew (`-80 ppm` slow AND `+80 ppm` fast companion crystal)
        //    at `staged_at == t4` with `1 us` return delay (`t1 = 499_998, t2 = 19_999, t3 = 19_999,
        //    t4 = 500_000`, true MCU uptime `20_000` at `t4`):
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut pong_buf = [0u8; MAX_WIRE_FRAME_LEN];

            let hello = mcu_ep.encode_hello(19_999, &mut pong_buf).unwrap();
            core.ingest_rx_bytes(500_000, hello);
            let ping = core.encode_ping(499_998, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(19_999, ping);
            let pong = mcu_ep
                .encode_next_pong(19_999, &mut pong_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(500_000, pong);

            for (comp_t, mcu_t, mode) in [
                (490_000_u64, 10_000_u64, CompanionMode::Disarmed),
                (491_000_u64, 11_000_u64, CompanionMode::HoldPosition),
            ] {
                let w = core
                    .encode_command_staged(comp_t, comp_t, comp_t, mode, &mut wire_buf)
                    .unwrap()
                    .unwrap();
                let (rx_us, cmd) = mcu_ep.ingest_rx_bytes(mcu_t, w).latest_command.unwrap();
                mux.update_companion_command(rx_us, cmd);
            }
            mux.request_network_arm(
                12_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: 12_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .unwrap();

            // `-80 ppm` slow companion: `300_000 us` true MCU stick age measures `299_976`
            // companion ticks (`source_comp = 200_024`), staged at `t4 = 500_000`.
            // `producer_mcu_us` floors at `t3 = 19_999`, while `source_age_us = 299_976 + 30 = 300_006`.
            let w_slow = core
                .encode_command_staged(500_000, 500_000, 200_024, teleop_one, &mut wire_buf)
                .unwrap()
                .unwrap();
            let (rx_us, cmd_slow) = mcu_ep
                .ingest_rx_bytes(20_001, w_slow)
                .latest_command
                .unwrap();
            assert_eq!(cmd_slow.producer_mcu_us, 19_999);
            assert_eq!(cmd_slow.source_age_us, 300_006);
            mux.update_companion_command(rx_us, cmd_slow);

            // Clamped to `0.0 m/s` (`deadman_active == true`) at `20_001` (`300_001 us` true stick age)
            // and `20_010` (`300_010 us` true stick age), and enters `McuFailsafe` at `220_001`!
            for mcu_t in [20_001_u64, 20_010] {
                let out = mux.step(mcu_t);
                assert!(
                    out.teleop_deadman_active(),
                    "slow-crystal stick must clamp at mcu_t = {mcu_t}"
                );
                assert_eq!(
                    out.command,
                    MuxCommand::CompanionTeleop {
                        velocity: VelocitySetpoint::ZERO,
                        deadman_active: true,
                    }
                );
            }
            assert_eq!(
                mux.step(220_001).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            // Slow companion non-teleop `HoldPosition` with `200_001 us` true age (`199_985` slow
            // companion ticks -> `scale_interval_upper_bound_us(199_985) = 200_005 > 200_000`)
            // is rejected at companion staging (`Ok(None)`).
            assert!(
                core.encode_command_staged(
                    500_000,
                    500_000,
                    500_000 - 199_985,
                    CompanionMode::HoldPosition,
                    &mut wire_buf
                )
                .unwrap()
                .is_none()
            );

            // `+80 ppm` fast companion: `299_000 us` true stick age (`299_024` fast companion ticks)
            // stays active (`1.0 m/s`) on arrival at `20_015`, then clamps by `21_001` (`300_001 us` true stick age).
            let w_fast_fresh = core
                .encode_command_staged(
                    500_000,
                    500_000,
                    500_000 - 299_024,
                    teleop_one,
                    &mut wire_buf,
                )
                .unwrap()
                .unwrap();
            let (rx_fast, cmd_fast) = mcu_ep
                .ingest_rx_bytes(20_015, w_fast_fresh)
                .latest_command
                .unwrap();
            assert_eq!(cmd_fast.source_age_us, 299_054);
            mux.update_companion_command(rx_fast, cmd_fast);
            assert!(!mux.step(20_015).teleop_deadman_active());
            assert!(mux.step(21_001).teleop_deadman_active());
        }

        // 3. Full-duplex `spawn_companion_trunk_io`: `6.2 ms` high-RTT `Pong`s + `250 Hz` telemetry
        //    expire health to `LinkHealthState::Syncing` after `1 s` and suppress staged command TX,
        //    then automatically re-lock and transmit the fresh staged command when RTT drops `< 5 ms`.
        let boot = Instant::now();
        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
        let high_rtt_mode = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let high_rtt_for_mcu = std::sync::Arc::clone(&high_rtt_mode);
        let (stop_tx, mut stop_rx) = watch::channel(false);

        let mcu_task = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            ep.reseed_session_nonce(0x7788_99AA);
            let mut rx_buf = [0u8; 256];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut tick = tokio::time::interval(Duration::from_millis(4));
            tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

            loop {
                tokio::select! {
                    biased;
                    _ = stop_rx.changed() => break,
                    read_res = mcu_rx.read(&mut rx_buf) => {
                        let Ok(n) = read_res else { break; };
                        if n == 0 { break; }
                        let chunk = rx_buf[..n].to_vec();
                        if high_rtt_for_mcu.load(std::sync::atomic::Ordering::Relaxed) {
                            tokio::time::sleep(Duration::from_micros(6_200)).await;
                        }
                        let now_us = compute_mcu_us(boot, 0);
                        let _ = ep.ingest_rx_bytes(now_us, &chunk);
                        while ep.has_pending_pong() {
                            let tx_us = compute_mcu_us(boot, 0);
                            let len = ep.encode_next_pong(tx_us, &mut wire_buf).unwrap().unwrap().len();
                            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                        }
                    }
                    _ = tick.tick() => {
                        let tx_us = compute_mcu_us(boot, 0);
                        let telem = sample_mcu_telemetry(tx_us, ControlAuthority::McuFailsafe, 0, 0);
                        if let (Some(slice), _) = ep.encode_next_outbound(tx_us, Some(telem), &mut wire_buf).unwrap() {
                            let len = slice.len();
                            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                        }
                    }
                }
            }
        });

        for _ in 0..20 {
            if handle.latest_health().clock_locked {
                break;
            }
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);

        // Inject `6.2 ms` RTT on `Ping`/`Pong` while `250 Hz` telemetry keeps streaming for `1.15 s`.
        high_rtt_mode.store(true, std::sync::atomic::Ordering::Relaxed);
        for _ in 0..230 {
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        let h_syncing = handle.latest_health();
        assert_eq!(h_syncing.state, LinkHealthState::Syncing);
        assert!(!h_syncing.clock_locked);
        assert!(h_syncing.rx_telemetry_frames > 200);

        // Stage a fresh command while `Syncing`: must be held back (`tx_commands_sent == 0`).
        assert!(handle.set_command_mode(CompanionMode::HoldPosition));
        for _ in 0..6 {
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().tx_commands_sent, 0);

        // Restore fast `< 1 ms` RTT: next `Ping`/`Pong` re-locks to `Healthy` and automatically
        // delivers the fresh staged `HoldPosition` command via `clock_lock_epoch` wakeup!
        high_rtt_mode.store(false, std::sync::atomic::Ordering::Relaxed);
        for _ in 0..12 {
            if handle.latest_health().tx_commands_sent >= 1 {
                break;
            }
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        let h_recovered = handle.latest_health();
        assert_eq!(h_recovered.state, LinkHealthState::Healthy);
        assert!(h_recovered.clock_locked);
        assert_eq!(h_recovered.tx_commands_sent, 1);

        let _ = handle.shutdown().await;
        let _ = stop_tx.send(true);
        let _ = mcu_task.await;
    }

    // spec: wire-link / Four-timestamp ping-pong microsecond clock synchronization
    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[test]
    fn single_packet_early_expiry_lower_bound_and_late_expiry_upper_bound_hold_under_oscillator_skew()
     {
        const CONSERVATIVE_EARLY_BUDGET_US: u64 = 5_285;
        let teleop_one = CompanionMode::TeleopVelocity {
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        };

        // Helper to arm an RC-optional Rover mux through the wire endpoint.
        let arm_mux = |core: &mut CompanionTrunkCore,
                       mcu_ep: &mut McuTrunkEndpoint<8>,
                       mux: &mut CommandMux,
                       comp_t: u64,
                       mcu_t: u64| {
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            for (dt, mode) in [
                (0_u64, CompanionMode::Disarmed),
                (1_000, CompanionMode::HoldPosition),
            ] {
                let w = core
                    .encode_command_staged(
                        comp_t + dt,
                        comp_t + dt,
                        comp_t + dt,
                        mode,
                        &mut wire_buf,
                    )
                    .unwrap()
                    .unwrap();
                let (rx_us, cmd) = mcu_ep
                    .ingest_rx_bytes(mcu_t + dt, w)
                    .latest_command
                    .unwrap();
                mux.update_companion_command(rx_us, cmd);
            }
            mux.request_network_arm(
                mcu_t + 2_000,
                NetworkArmRequest {
                    seq: 1,
                    timestamp_us: mcu_t + 2_000,
                    clock_locked: true,
                    vehicle_stationary: true,
                },
            )
            .unwrap();
        };

        // Helper to deliver one `McuTelemetry` frame (draining any due `Hello` first) so
        // transport RX stays fresh without advancing `ClockSync`'s accepted `Pong` anchor.
        let deliver_telem = |core: &mut CompanionTrunkCore,
                             mcu_ep: &mut McuTrunkEndpoint<8>,
                             comp_t: u64,
                             mcu_t: u64,
                             authority: ControlAuthority| {
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let telem = sample_mcu_telemetry(mcu_t, authority, 0, 0);
            let mut got_telem = false;
            for _ in 0..2 {
                let (Some(out_w), consumed) = mcu_ep
                    .encode_next_outbound(mcu_t, Some(telem), &mut mcu_buf)
                    .unwrap()
                else {
                    break;
                };
                if core.ingest_rx_bytes(comp_t, out_w).is_some() {
                    got_telem = true;
                }
                if consumed {
                    break;
                }
            }
            assert!(got_telem, "telemetry frame must decode at comp_t={comp_t}");
        };

        // 1. PR #65 / #72 `+80 ppm` `HoldPosition` trace (`d_fwd = 1 us`, `d_rev = 4_999 us`,
        //    `sync_age = 1_000_000 us`): true MCU staging time `2_005_080 us`, stamp `1_999_876 us`.
        //    Failsafe fires at MCU tick `2_199_877` (true MCU age `194_797 us`, `5_204 us` early;
        //    companion elapsed age `194_781 us`, `5_220 us` early `<= 5_285 us`) and is active by
        //    `200_001 us` late bound (`2_205_081`).
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            let hello = mcu_ep.encode_hello(1_000_000, &mut mcu_buf).unwrap();
            core.ingest_rx_bytes(1_000_000, hello);
            let ping = core.encode_ping(1_000_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(1_000_001, ping);
            let pong = mcu_ep
                .encode_next_pong(1_000_001, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(1_005_000, pong);
            arm_mux(&mut core, &mut mcu_ep, &mut mux, 1_006_000, 1_006_000);

            // Keep transport RX fresh out to `c = 2_005_000` (`sync_age = 1_000_000 us`).
            for step in 1..=10_u64 {
                let comp_t = 1_005_000 + step * 100_000;
                let mcu_t = 1_005_000 + step * 100_008;
                deliver_telem(
                    &mut core,
                    &mut mcu_ep,
                    comp_t,
                    mcu_t,
                    ControlAuthority::CompanionAutonomous,
                );
            }

            let w = core
                .encode_command_staged(
                    2_005_000,
                    2_005_000,
                    2_005_000,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                )
                .unwrap()
                .expect("HoldPosition at exact 1_000_000 us sync age must encode");
            let (rx_us, cmd) = mcu_ep.ingest_rx_bytes(2_005_081, w).latest_command.unwrap();
            assert_eq!(cmd.producer_mcu_us, 1_999_876);
            assert_eq!(cmd.source_age_us, 0);
            mux.update_companion_command(rx_us, cmd);

            // Early-expiry lower bound: active through `2_199_876` (`194_796 us` true MCU age).
            assert_eq!(
                mux.step(2_199_876).command,
                MuxCommand::CompanionAutonomous(bbcore::AutonomousAction::HoldPosition)
            );
            // Exact failsafe transition at `2_199_877` (`194_797 us` true MCU age, `5_204 us` early).
            assert_eq!(
                mux.step(2_199_877).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
            assert_eq!(2_205_081 - 2_199_877, 5_204);
            // Companion-clock early expiry (`floor(194_797 * 1_000_000 / 1_000_080) = 194_781 us`):
            let comp_age_80 = (194_797_u64 * 1_000_000) / 1_000_080;
            assert_eq!(comp_age_80, 194_781);
            assert!(200_001 - comp_age_80 <= CONSERVATIVE_EARLY_BUDGET_US);
            // Late-expiry upper bound: failsafe holds at `M_s + 200_001`.
            assert_eq!(
                mux.step(2_205_081).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
        }

        // 2. Worst-case `+100 ppm` (`M(c) = floor(1.0001 * c)`, `d_rev_mcu = 5_001` with rounding,
        //    `sync_age = 1_000_000`) for both `HoldPosition` (`200 ms`) and `TeleopVelocity` (`300 ms`).
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            let hello = mcu_ep.encode_hello(1_005_100, &mut mcu_buf).unwrap();
            core.ingest_rx_bytes(1_005_000, hello);
            let ping = core.encode_ping(1_005_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(1_005_100, ping);
            let pong = mcu_ep
                .encode_next_pong(1_005_100, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(1_010_000, pong);
            arm_mux(&mut core, &mut mcu_ep, &mut mux, 1_011_000, 1_011_101);

            for step in 1..=10_u64 {
                let comp_t = 1_010_000 + step * 100_000;
                let mcu_t = (comp_t * 10_001) / 10_000;
                deliver_telem(
                    &mut core,
                    &mut mcu_ep,
                    comp_t,
                    mcu_t,
                    ControlAuthority::CompanionAutonomous,
                );
            }

            // (a) `HoldPosition` at `c_s = 2_010_000` (`M_s = 2_010_201`):
            let w_hold = core
                .encode_command_staged(
                    2_010_000,
                    2_010_000,
                    2_010_000,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                )
                .unwrap()
                .unwrap();
            let (rx_hold, cmd_hold) = mcu_ep
                .ingest_rx_bytes(2_010_202, w_hold)
                .latest_command
                .unwrap();
            assert_eq!(cmd_hold.producer_mcu_us, 2_004_975);
            mux.update_companion_command(rx_hold, cmd_hold);
            assert_eq!(
                mux.step(2_204_975).command,
                MuxCommand::CompanionAutonomous(bbcore::AutonomousAction::HoldPosition)
            );
            assert_eq!(
                mux.step(2_204_976).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
            assert_eq!(2_210_202 - 2_204_976, 5_226);
            // Companion tick reaching `M = 2_204_976` is `c_exp = 2_204_756` (`194_756 us` elapsed -> `5_245 us` early).
            assert_eq!((2_204_755_u64 * 10_001) / 10_000, 2_204_975);
            assert_eq!((2_204_756_u64 * 10_001) / 10_000, 2_204_976);
            assert_eq!(200_001 - (2_204_756 - 2_010_000), 5_245);
            assert!(200_001 - (2_204_756 - 2_010_000) <= CONSERVATIVE_EARLY_BUDGET_US);
            assert_eq!(
                mux.step(2_210_202).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            // (b) `TeleopVelocity` (`source_comp = 1_810_000`, `M_src = 1_810_181`) at `c_s = 2_010_000`:
            let mut mux_teleop =
                CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut core_t =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_t_ep = McuTrunkEndpoint::<8>::new();
            let hello_t = mcu_t_ep.encode_hello(1_005_100, &mut mcu_buf).unwrap();
            core_t.ingest_rx_bytes(1_005_000, hello_t);
            let ping_t = core_t.encode_ping(1_005_000, &mut wire_buf).unwrap();
            let _ = mcu_t_ep.ingest_rx_bytes(1_005_100, ping_t);
            let pong_t = mcu_t_ep
                .encode_next_pong(1_005_100, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core_t.ingest_rx_bytes(1_010_000, pong_t);
            arm_mux(
                &mut core_t,
                &mut mcu_t_ep,
                &mut mux_teleop,
                1_011_000,
                1_011_101,
            );
            for step in 1..=10_u64 {
                let comp_t = 1_010_000 + step * 100_000;
                let mcu_t = (comp_t * 10_001) / 10_000;
                deliver_telem(
                    &mut core_t,
                    &mut mcu_t_ep,
                    comp_t,
                    mcu_t,
                    ControlAuthority::CompanionTeleop,
                );
            }

            let w_tel = core_t
                .encode_command_staged(2_010_000, 2_010_000, 1_810_000, teleop_one, &mut wire_buf)
                .unwrap()
                .unwrap();
            let (rx_tel, cmd_tel) = mcu_t_ep
                .ingest_rx_bytes(2_010_202, w_tel)
                .latest_command
                .unwrap();
            assert_eq!(cmd_tel.producer_mcu_us, 2_004_975);
            assert_eq!(cmd_tel.source_age_us, 200_020);
            mux_teleop.update_companion_command(rx_tel, cmd_tel);

            assert!(!mux_teleop.step(2_104_955).teleop_deadman_active());
            assert!(mux_teleop.step(2_104_956).teleop_deadman_active());
            assert_eq!(2_110_182 - 2_104_956, 5_226);
            // Companion tick reaching `M = 2_104_956` is `c_exp = 2_104_746` (`294_746 us` stick age -> `5_255 us` early).
            assert_eq!((2_104_745_u64 * 10_001) / 10_000, 2_104_955);
            assert_eq!((2_104_746_u64 * 10_001) / 10_000, 2_104_956);
            assert_eq!(300_001 - (2_104_746 - 1_810_000), 5_255);
            assert!(300_001 - (2_104_746 - 1_810_000) <= CONSERVATIVE_EARLY_BUDGET_US);
            // Late-expiry upper bounds: deadman at `M_src + 300_001`, failsafe at `M_s + 200_001`.
            assert!(mux_teleop.step(2_110_182).teleop_deadman_active());
            assert_eq!(
                mux_teleop.step(2_210_202).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );

            // (c) Already-expired `400_000 us`-old teleop stick (`source_comp = 1_610_000`)
            //     encodes `source_age_us = 400_040` and clamps immediately on arrival (no remaining
            //     hold window to expire early).
            let w_stale_stick = core_t
                .encode_command_staged(2_010_000, 2_010_000, 1_610_000, teleop_one, &mut wire_buf)
                .unwrap()
                .unwrap();
            let (rx_stale, cmd_stale) = mcu_t_ep
                .ingest_rx_bytes(2_010_203, w_stale_stick)
                .latest_command
                .unwrap();
            assert_eq!(cmd_stale.source_age_us, 400_040);
            let mut mux_stale_stick =
                CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            mux_stale_stick.update_companion_command(rx_stale, cmd_stale);
            assert!(mux_stale_stick.step(rx_stale).teleop_deadman_active());
        }

        // 3. Opposite skew (`-100 ppm` slow MCU, `M(c) = floor(0.9999 * c)`, `d_rev_mcu = 4_999`,
        //    `source_age_raw = 250_000`): both early-expiry (`<= 5_285 us`) and late-expiry bounds hold.
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            let hello = mcu_ep.encode_hello(1_000_000, &mut mcu_buf).unwrap();
            core.ingest_rx_bytes(1_000_000, hello);
            let ping = core.encode_ping(1_000_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(999_900, ping);
            let pong = mcu_ep
                .encode_next_pong(999_900, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(1_005_000, pong);
            arm_mux(&mut core, &mut mcu_ep, &mut mux, 1_006_000, 1_005_899);

            for step in 1..=10_u64 {
                let comp_t = 1_005_000 + step * 100_000;
                let mcu_t = (comp_t * 9_999) / 10_000;
                deliver_telem(
                    &mut core,
                    &mut mcu_ep,
                    comp_t,
                    mcu_t,
                    ControlAuthority::CompanionTeleop,
                );
            }

            let w = core
                .encode_command_staged(2_005_000, 2_005_000, 1_755_000, teleop_one, &mut wire_buf)
                .unwrap()
                .unwrap();
            let (rx_us, cmd) = mcu_ep.ingest_rx_bytes(2_004_800, w).latest_command.unwrap();
            assert_eq!(cmd.producer_mcu_us, 1_999_775);
            assert_eq!(cmd.source_age_us, 250_025);
            mux.update_companion_command(rx_us, cmd);

            assert!(!mux.step(2_049_750).teleop_deadman_active());
            assert!(mux.step(2_049_751).teleop_deadman_active());
            // `M_src = floor(0.9999 * 1_755_000) = 1_754_824` -> MCU early expiry `5_074 us <= 5_285 us`.
            assert_eq!(2_054_825 - 2_049_751, 5_074);
            assert!(2_054_825 - 2_049_751 <= CONSERVATIVE_EARLY_BUDGET_US);
            // Companion tick reaching `M = 2_049_751` is `2_049_956` (`294_956 us` -> `5_045 us` early).
            assert_eq!((2_049_955_u64 * 9_999) / 10_000, 2_049_750);
            assert_eq!((2_049_956_u64 * 9_999) / 10_000, 2_049_751);
            assert_eq!(300_001 - (2_049_956 - 1_755_000), 5_045);
            assert!(300_001 - (2_049_956 - 1_755_000) <= CONSERVATIVE_EARLY_BUDGET_US);
            // Late-expiry upper bounds hold.
            assert!(mux.step(2_054_825).teleop_deadman_active());
            assert_eq!(
                mux.step(2_204_800).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
        }

        // 4. Two-`Pong` return-delay drop (`5_000 us -> 1 us`) under `+100 ppm` through trunk + mux:
        //    slew lag (`2_001 us`) shifts `HoldPosition` failsafe `2_029 us` early (`<= 5_285 us`).
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            let hello = mcu_ep.encode_hello(100_010, &mut mcu_buf).unwrap();
            core.ingest_rx_bytes(100_000, hello);
            let p1 = core.encode_ping(100_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(100_010, p1);
            let pong1 = mcu_ep
                .encode_next_pong(100_010, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(105_000, pong1);
            arm_mux(&mut core, &mut mcu_ep, &mut mux, 106_000, 106_010);

            let p2 = core.encode_ping(125_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(125_012, p2);
            let pong2 = mcu_ep
                .encode_next_pong(125_012, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(125_001, pong2);

            let w = core
                .encode_command_staged(
                    135_001,
                    135_001,
                    135_001,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                )
                .unwrap()
                .unwrap();
            let (rx_us, cmd) = mcu_ep.ingest_rx_bytes(135_015, w).latest_command.unwrap();
            assert_eq!(cmd.producer_mcu_us, 132_985);
            mux.update_companion_command(rx_us, cmd);

            assert_eq!(
                mux.step(332_985).command,
                MuxCommand::CompanionAutonomous(bbcore::AutonomousAction::HoldPosition)
            );
            assert_eq!(
                mux.step(332_986).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
            assert_eq!(335_015 - 332_986, 2_029);
            assert!(335_015 - 332_986 <= CONSERVATIVE_EARLY_BUDGET_US);
            assert_eq!(
                mux.step(335_015).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
        }

        // 5. `60 s` gap between two accepted `Pong`s under `+100 ppm` while `McuTelemetry` keeps
        //    transport RX alive: `CompanionTrunkCore::expire_if_stale` clears `ClockSync` lock
        //    before observing the second `Pong`, so `offset_us` re-locks directly at `6_100`
        //    (instead of slewing `100 -> 600` to a `5_527 us` shortfall) and `HoldPosition`
        //    expires only `127 us` early (`<= 5_285 us`) and still fails safe by `200_001 us`.
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut mcu_ep = McuTrunkEndpoint::<8>::new();
            let mut mux = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            let hello = mcu_ep.encode_hello(1_000_200, &mut mcu_buf).unwrap();
            core.ingest_rx_bytes(1_000_000, hello);
            let p1 = core.encode_ping(1_000_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(1_000_200, p1);
            let pong1 = mcu_ep
                .encode_next_pong(1_000_200, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(1_000_200, pong1);
            assert_eq!(core.snapshot(1_000_200).offset_us, Some(100));

            // Keep transport RX alive at `100 ms` intervals for `60 s` without another `Pong`:
            // lock lapses to `Syncing` after `1 s` via `DEFAULT_MAX_SYNC_AGE_US`.
            for step in 1..=599_u64 {
                let comp_t = 1_000_200 + step * 100_000;
                let mcu_t = (comp_t * 10_001) / 10_000;
                deliver_telem(
                    &mut core,
                    &mut mcu_ep,
                    comp_t,
                    mcu_t,
                    ControlAuthority::McuFailsafe,
                );
            }
            let snap_before = core.snapshot(60_999_000);
            assert_eq!(snap_before.state, LinkHealthState::Syncing);
            assert!(!snap_before.clock_locked);

            let p2 = core.encode_ping(61_000_000, &mut wire_buf).unwrap();
            let _ = mcu_ep.ingest_rx_bytes(61_006_200, p2);
            let pong2 = mcu_ep
                .encode_next_pong(61_006_200, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(61_000_200, pong2);
            assert_eq!(core.clock_lock_epoch(), 2);
            assert_eq!(core.snapshot(61_000_200).offset_us, Some(6_100));

            arm_mux(&mut core, &mut mcu_ep, &mut mux, 61_002_000, 61_008_100);

            let w = core
                .encode_command_staged(
                    61_010_200,
                    61_010_200,
                    61_010_200,
                    CompanionMode::HoldPosition,
                    &mut wire_buf,
                )
                .unwrap()
                .unwrap();
            let (rx_us, cmd) = mcu_ep
                .ingest_rx_bytes(61_016_302, w)
                .latest_command
                .unwrap();
            assert_eq!(cmd.producer_mcu_us, 61_016_174);
            mux.update_companion_command(rx_us, cmd);

            assert_eq!(
                mux.step(61_216_174).command,
                MuxCommand::CompanionAutonomous(bbcore::AutonomousAction::HoldPosition)
            );
            assert_eq!(
                mux.step(61_216_175).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
            assert_eq!(61_216_302 - 61_216_175, 127);
            assert!(61_216_302 - 61_216_175 <= CONSERVATIVE_EARLY_BUDGET_US);
            assert_eq!(
                mux.step(61_216_302).command,
                MuxCommand::McuFailsafe(FailsafeAction::Disarm)
            );
        }
    }

    // spec: wire-link / Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[test]
    fn parse_trunk_args_bench_hold_and_imu_snapshot_fields_enforce_exact_semantics() {
        let def = parse_trunk_args(&[]).unwrap();
        assert!(!def.bench_hold);

        let hold = parse_trunk_args(&[
            "--serial-port".into(),
            "/dev/ttyAMA3".into(),
            "--baud".into(),
            "921600".into(),
            "--bench-hold".into(),
            "--duration-ms".into(),
            "10000".into(),
        ])
        .unwrap();
        assert!(hold.bench_hold);
        assert_eq!(hold.duration_ms, Some(10_000));

        let mut core = CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        let s0 = core.snapshot(0);
        assert!(!s0.mcu_imu_available);
        assert!(!s0.mcu_imu_latest_ok);
        assert_eq!(s0.mcu_imu_sample_age_us, None);
        assert_eq!(s0.mcu_imu_fault_count, 0);

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Pre-boot `Unavailable` with non-zero fault count.
        let mut t_unavail = sample_mcu_telemetry(50_000, ControlAuthority::McuFailsafe, 0, 0);
        t_unavail.imu = ImuTelemetry::Unavailable;
        t_unavail.imu_fault_count = 3;
        let w = encode_mcu_frame(&McuFrame::Telemetry(t_unavail), &mut wire_buf).unwrap();
        let _ = core.ingest_rx_bytes(50_000, w);
        let s1 = core.snapshot(50_000);
        assert!(!s1.mcu_imu_available);
        assert!(!s1.mcu_imu_latest_ok);
        assert_eq!(s1.mcu_imu_sample_age_us, None);
        assert_eq!(s1.mcu_imu_fault_count, 3);

        // 2. Exact zero-age boundary (`uptime_us == sample_mcu_us`).
        let mut t_live = sample_mcu_telemetry(100_000, ControlAuthority::McuFailsafe, 0, 0);
        t_live.imu_fault_count = 3;
        let w = encode_mcu_frame(&McuFrame::Telemetry(t_live), &mut wire_buf).unwrap();
        let _ = core.ingest_rx_bytes(100_000, w);
        let s2 = core.snapshot(100_000);
        assert!(s2.mcu_imu_available);
        assert!(s2.mcu_imu_latest_ok);
        assert_eq!(s2.mcu_imu_sample_age_us, Some(0));
        assert_eq!(s2.mcu_imu_fault_count, 3);

        // 3. Disconnected / missed-poll sample (`latest_read_ok == false`, exact age `48_000 us`).
        let mut t_stale = sample_mcu_telemetry(148_000, ControlAuthority::McuFailsafe, 0, 0);
        t_stale.imu = ImuTelemetry::Sample {
            sample_mcu_us: 100_000,
            latest_read_ok: false,
            body_rates_rad_s: [0.02, -0.01, 0.05],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 29.0,
        };
        t_stale.imu_fault_count = 15;
        let w = encode_mcu_frame(&McuFrame::Telemetry(t_stale), &mut wire_buf).unwrap();
        let _ = core.ingest_rx_bytes(148_000, w);
        let s3 = core.snapshot(148_000);
        assert!(s3.mcu_imu_available);
        assert!(!s3.mcu_imu_latest_ok);
        assert_eq!(s3.mcu_imu_sample_age_us, Some(48_000));
        assert_eq!(s3.mcu_imu_fault_count, 15);

        // 4. Corrupt future timestamp (`sample_mcu_us > uptime_us`) yields `None` age.
        let mut t_future = sample_mcu_telemetry(150_000, ControlAuthority::McuFailsafe, 0, 0);
        t_future.imu = ImuTelemetry::Sample {
            sample_mcu_us: 150_001,
            latest_read_ok: true,
            body_rates_rad_s: [0.02, -0.01, 0.05],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 29.0,
        };
        let w = encode_mcu_frame(&McuFrame::Telemetry(t_future), &mut wire_buf).unwrap();
        let _ = core.ingest_rx_bytes(150_000, w);
        let s4 = core.snapshot(150_000);
        assert!(s4.mcu_imu_available);
        assert_eq!(s4.mcu_imu_sample_age_us, None);
        assert_eq!(s4.mcu_domain, Some(VehicleDomain::Quadcopter));
        assert_eq!(s4.mcu_param_status, Some(ParamLoadStatus::Loaded));

        // 5. Param load failure frames surface `mcu_domain = None` and each distinct `ParamLoadStatus`.
        for (idx, status) in [
            ParamLoadStatus::UnsupportedNewerVersion,
            ParamLoadStatus::CorruptUnrecovered,
            ParamLoadStatus::FlashReadFailed,
        ]
        .into_iter()
        .enumerate()
        {
            let ts = 160_000 + (idx as u64) * 4_000;
            let mut fault_t = sample_mcu_telemetry(ts, ControlAuthority::McuFailsafe, 0, 0);
            fault_t.domain = None;
            fault_t.param_status = status;
            let w = encode_mcu_frame(&McuFrame::Telemetry(fault_t), &mut wire_buf).unwrap();
            let _ = core.ingest_rx_bytes(ts, w);
            let snap = core.snapshot(ts);
            assert_eq!(snap.mcu_domain, None);
            assert_eq!(snap.mcu_param_status, Some(status));
        }
    }

    // spec: wire-link / Boot parameter load status and explicit unknown vehicle domain in McuTelemetry (Wire v4)
    #[tokio::test(start_paused = true)]
    async fn boot_session_change_invalidates_domain_and_param_status_until_next_telemetry() {
        let mut core = CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        let (tap_tx, mut tap_rx) = broadcast::channel(32);
        core.set_tap(tap_tx);
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        let send_hello = |core: &mut CompanionTrunkCore,
                          comp_us: u64,
                          nonce: u32,
                          build_id: u64,
                          buf: &mut [u8; MAX_WIRE_FRAME_LEN]| {
            let h = HelloFrame {
                wire_version: WIRE_PROTOCOL_VERSION,
                schema_hash: WIRE_SCHEMA_HASH,
                build_id,
                session_nonce: nonce,
                last_arm_seq: None,
            };
            let w = encode_mcu_frame(&McuFrame::Hello(h), buf).unwrap();
            core.ingest_rx_bytes(comp_us, w)
        };

        let send_matched_pong =
            |core: &mut CompanionTrunkCore,
             t1: u64,
             t2_mcu: u64,
             t3_mcu: u64,
             t4: u64,
             buf: &mut [u8; MAX_WIRE_FRAME_LEN]| {
                let ping_wire = core.encode_ping(t1, buf).unwrap().to_vec();
                core.note_ping_sent();
                let ping = match decode_companion_frame(&ping_wire).unwrap() {
                    CompanionFrame::Ping(p) => p,
                    other => panic!("expected Ping, got {other:?}"),
                };
                let pong = PongFrame {
                    ping_seq: ping.ping_seq,
                    t1_companion_tx_us: ping.t1_companion_tx_us,
                    t2_mcu_rx_us: t2_mcu,
                    t3_mcu_tx_us: t3_mcu,
                };
                let w = encode_mcu_frame(&McuFrame::Pong(pong), buf).unwrap();
                core.ingest_rx_bytes(t4, w)
            };

        // 1. Loaded -> Fault across changed Hello.session_nonce + matched Pong (control-frame-only interval):
        let _ = send_hello(&mut core, 10_000, 1, 1, &mut wire_buf);
        let mut boot1_telem = sample_mcu_telemetry(500_000, ControlAuthority::McuFailsafe, 0, 0);
        boot1_telem.domain = Some(VehicleDomain::Rover);
        boot1_telem.param_status = ParamLoadStatus::Loaded;
        let w = encode_mcu_frame(&McuFrame::Telemetry(boot1_telem), &mut wire_buf).unwrap();
        assert_eq!(core.ingest_rx_bytes(14_000, w), Some(boot1_telem));
        let s1 = core.snapshot(14_000);
        assert_eq!(s1.peer_build_id, Some(1));
        assert_eq!(s1.mcu_domain, Some(VehicleDomain::Rover));
        assert_eq!(s1.mcu_param_status, Some(ParamLoadStatus::Loaded));

        // Boot 2 sends Hello(nonce=2, build=2) + matched Pong before any boot-2 telemetry.
        assert_eq!(send_hello(&mut core, 20_000, 2, 2, &mut wire_buf), None);
        assert_eq!(
            send_matched_pong(&mut core, 21_000, 5_000, 5_100, 21_400, &mut wire_buf),
            None
        );
        let s_between_1 = core.snapshot(21_400);
        assert_eq!(s_between_1.state, LinkHealthState::Healthy);
        assert_eq!(s_between_1.peer_build_id, Some(2));
        assert_eq!(s_between_1.mcu_domain, None);
        assert_eq!(s_between_1.mcu_param_status, None);

        // Boot 2 then emits CorruptUnrecovered telemetry.
        let mut boot2_fault = sample_mcu_telemetry(8_000, ControlAuthority::McuFailsafe, 0, 0);
        boot2_fault.domain = None;
        boot2_fault.param_status = ParamLoadStatus::CorruptUnrecovered;
        let w = encode_mcu_frame(&McuFrame::Telemetry(boot2_fault), &mut wire_buf).unwrap();
        assert_eq!(core.ingest_rx_bytes(24_000, w), Some(boot2_fault));
        let s2 = core.snapshot(24_000);
        assert_eq!(s2.mcu_domain, None);
        assert_eq!(
            s2.mcu_param_status,
            Some(ParamLoadStatus::CorruptUnrecovered)
        );

        // 2. Fault -> Loaded across changed Hello.session_nonce + matched Pong (control-frame-only interval):
        assert_eq!(send_hello(&mut core, 30_000, 3, 3, &mut wire_buf), None);
        assert_eq!(
            send_matched_pong(&mut core, 31_000, 4_000, 4_100, 31_400, &mut wire_buf),
            None
        );
        let s_between_2 = core.snapshot(31_400);
        assert_eq!(s_between_2.state, LinkHealthState::Healthy);
        assert_eq!(s_between_2.peer_build_id, Some(3));
        assert_eq!(s_between_2.mcu_domain, None);
        assert_eq!(s_between_2.mcu_param_status, None);

        let mut boot3_loaded = sample_mcu_telemetry(500_000, ControlAuthority::McuFailsafe, 0, 0);
        boot3_loaded.domain = Some(VehicleDomain::SurfaceBoat);
        boot3_loaded.param_status = ParamLoadStatus::Loaded;
        let w = encode_mcu_frame(&McuFrame::Telemetry(boot3_loaded), &mut wire_buf).unwrap();
        assert_eq!(core.ingest_rx_bytes(35_000, w), Some(boot3_loaded));
        let s3 = core.snapshot(35_000);
        assert_eq!(s3.mcu_domain, Some(VehicleDomain::SurfaceBoat));
        assert_eq!(s3.mcu_param_status, Some(ParamLoadStatus::Loaded));

        // 3. Regressing matched Pong WITHOUT a new Hello clears boot-3 diagnosis (even across >200 ms stale gap):
        core.expire_if_stale(300_000);
        assert_eq!(
            send_matched_pong(&mut core, 305_000, 10_000, 10_100, 305_400, &mut wire_buf),
            None
        );
        let s_pong_reg = core.snapshot(305_400);
        assert_eq!(s_pong_reg.state, LinkHealthState::Healthy);
        assert_eq!(s_pong_reg.mcu_domain, None);
        assert_eq!(s_pong_reg.mcu_param_status, None);

        // 3b. Stale-gap matched Pong regression INSIDE the 20 ms cross-stream skew tolerance
        //     (`500_010` < prior Pong `512_010`, while `500_010 + 20_000 >= 510_000` telemetry uptime)
        //     must still clear boot diagnosis via retained `last_pong_mcu_t3_us`, while an advancing
        //     Pong (`1_512_010`) preserves the same-boot diagnosis across both Loaded and Faulted states:
        for (start_domain, start_status) in [
            (Some(VehicleDomain::Rover), ParamLoadStatus::Loaded),
            (None, ParamLoadStatus::CorruptUnrecovered),
        ] {
            for (next_t2, next_t3, should_clear) in [
                (500_000_u64, 500_010_u64, true),
                (489_990_u64, 490_000_u64, true),
                (512_000_u64, 512_009_u64, true),
                (1_512_000_u64, 1_512_010_u64, false),
            ] {
                let mut stale_core = CompanionTrunkCore::new(200_000, 5_000, 1_000);
                assert_eq!(
                    send_hello(&mut stale_core, 100_000, 1, 1, &mut wire_buf),
                    None
                );
                let mut start_telem =
                    sample_mcu_telemetry(510_000, ControlAuthority::McuFailsafe, 0, 0);
                start_telem.domain = start_domain;
                start_telem.param_status = start_status;
                let w = encode_mcu_frame(&McuFrame::Telemetry(start_telem), &mut wire_buf).unwrap();
                assert_eq!(stale_core.ingest_rx_bytes(108_000, w), Some(start_telem));
                assert_eq!(
                    send_matched_pong(
                        &mut stale_core,
                        110_000,
                        512_000,
                        512_010,
                        110_110,
                        &mut wire_buf
                    ),
                    None
                );
                let s_before = stale_core.snapshot(110_110);
                assert_eq!(s_before.state, LinkHealthState::Healthy);
                assert!(s_before.clock_locked);
                assert_eq!(s_before.mcu_domain, start_domain);
                assert_eq!(s_before.mcu_param_status, Some(start_status));

                // Cross stale timeout (>200 ms silence): clock lock & inflight pings clear, boot diagnosis retained.
                stale_core.expire_if_stale(1_109_000);
                let s_stale = stale_core.snapshot(1_109_000);
                assert_eq!(s_stale.state, LinkHealthState::Stale);
                assert!(!s_stale.clock_locked);
                assert_eq!(s_stale.mcu_domain, start_domain);
                assert_eq!(s_stale.mcu_param_status, Some(start_status));

                // Fresh post-stale Ping/Pong before any replacement Hello or Telemetry:
                assert_eq!(
                    send_matched_pong(
                        &mut stale_core,
                        1_110_000,
                        next_t2,
                        next_t3,
                        1_110_110,
                        &mut wire_buf
                    ),
                    None
                );
                let s_after = stale_core.snapshot(1_110_110);
                assert_eq!(s_after.state, LinkHealthState::Healthy);
                assert!(s_after.clock_locked);
                assert_eq!(s_after.valid_clock_samples, 2);
                assert_eq!(s_after.rejected_clock_samples, 0);
                assert_eq!(s_after.unmatched_pongs, 0);
                if should_clear {
                    assert_eq!(s_after.mcu_domain, None);
                    assert_eq!(s_after.mcu_param_status, None);
                } else {
                    assert_eq!(s_after.mcu_domain, start_domain);
                    assert_eq!(s_after.mcu_param_status, Some(start_status));
                }
            }
        }

        // 4. Regressing Telemetry supplies the new boot's diagnosis directly:
        let mut boot4_loaded = sample_mcu_telemetry(600_000, ControlAuthority::McuFailsafe, 0, 0);
        boot4_loaded.domain = Some(VehicleDomain::Quadcopter);
        boot4_loaded.param_status = ParamLoadStatus::Loaded;
        let w = encode_mcu_frame(&McuFrame::Telemetry(boot4_loaded), &mut wire_buf).unwrap();
        let _ = core.ingest_rx_bytes(310_000, w);
        assert_eq!(
            core.snapshot(310_000).mcu_domain,
            Some(VehicleDomain::Quadcopter)
        );

        let mut boot5_fault = sample_mcu_telemetry(4_000, ControlAuthority::McuFailsafe, 0, 0);
        boot5_fault.domain = None;
        boot5_fault.param_status = ParamLoadStatus::FlashReadFailed;
        let w = encode_mcu_frame(&McuFrame::Telemetry(boot5_fault), &mut wire_buf).unwrap();
        assert_eq!(core.ingest_rx_bytes(314_000, w), Some(boot5_fault));
        let s5 = core.snapshot(314_000);
        assert_eq!(s5.mcu_domain, None);
        assert_eq!(s5.mcu_param_status, Some(ParamLoadStatus::FlashReadFailed));

        // 5. Coalesced single-chunk [Telemetry(old boot), Hello(new boot)] clears chunk return and snapshot:
        let mut coalesced = Vec::new();
        let mut old_t = sample_mcu_telemetry(20_000, ControlAuthority::McuFailsafe, 0, 0);
        old_t.domain = Some(VehicleDomain::Rover);
        old_t.param_status = ParamLoadStatus::Loaded;
        coalesced.extend_from_slice(
            encode_mcu_frame(&McuFrame::Telemetry(old_t), &mut wire_buf).unwrap(),
        );
        coalesced.extend_from_slice(
            encode_mcu_frame(
                &McuFrame::Hello(HelloFrame {
                    wire_version: WIRE_PROTOCOL_VERSION,
                    schema_hash: WIRE_SCHEMA_HASH,
                    build_id: 9,
                    session_nonce: 9,
                    last_arm_seq: None,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        assert_eq!(core.ingest_rx_bytes(320_000, &coalesced), None);
        let s_coal = core.snapshot(320_000);
        assert_eq!(s_coal.mcu_domain, None);
        assert_eq!(s_coal.mcu_param_status, None);

        // 6. CRC-valid raw Wire v4 payload with inconsistent (Some(Quad), FlashReadFailed) is rejected by trunk:
        while tap_rx.try_recv().is_ok() {}
        let prev_telem_frames = core.snapshot(320_000).rx_telemetry_frames;
        let prev_decode_errs = core.snapshot(320_000).rx_decode_errors;
        let mut bad_payload = [0u8; 30];
        bad_payload[0] = 0x00; // McuFrame::Telemetry
        bad_payload[1] = 24;
        bad_payload[2] = 0x01; // Option::Some
        bad_payload[3] = 0x00; // Quadcopter
        bad_payload[4] = 0x03; // ParamLoadStatus::FlashReadFailed
        bad_payload[5] = 0x03; // McuFailsafe
        bad_payload[7..11].copy_from_slice(&1.0f32.to_le_bytes());
        bad_payload[25] = 0x01;
        bad_payload[26] = 0x02;
        let bad_wire = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION,
            WireDirection::McuToCompanion.as_byte(),
            WIRE_SCHEMA_HASH,
            &bad_payload,
            &mut wire_buf,
        )
        .unwrap();
        assert_eq!(core.ingest_rx_bytes(324_000, bad_wire), None);
        let s_bad = core.snapshot(324_000);
        assert_eq!(s_bad.rx_telemetry_frames, prev_telem_frames);
        assert_eq!(s_bad.rx_decode_errors, prev_decode_errs + 1);
        assert_eq!(s_bad.mcu_domain, None);
        assert_eq!(s_bad.mcu_param_status, None);
        assert!(tap_rx.try_recv().is_err());

        // 7. Async CompanionTrunkHandle watch (`latest_telemetry` + `latest_health`) clears across
        //    both coalesced `[Telemetry(boot 1), Hello(boot 2)]` and separate control-frame-only intervals:
        let (comp_side, mut mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

        let mut chunk1 = Vec::new();
        chunk1.extend_from_slice(
            encode_mcu_frame(
                &McuFrame::Hello(HelloFrame {
                    wire_version: WIRE_PROTOCOL_VERSION,
                    schema_hash: WIRE_SCHEMA_HASH,
                    build_id: 101,
                    session_nonce: 101,
                    last_arm_seq: None,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        chunk1.extend_from_slice(
            encode_mcu_frame(&McuFrame::Telemetry(boot1_telem), &mut wire_buf).unwrap(),
        );
        mcu_side.write_all(&chunk1).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(handle.latest_telemetry(), Some(boot1_telem));
        assert_eq!(
            handle.latest_health().mcu_domain,
            Some(VehicleDomain::Rover)
        );
        assert_eq!(
            handle.latest_health().mcu_param_status,
            Some(ParamLoadStatus::Loaded)
        );

        // Coalesced [Telemetry(boot 1), Hello(boot 2)] must clear watch and health to None.
        let mut chunk2 = Vec::new();
        chunk2.extend_from_slice(
            encode_mcu_frame(&McuFrame::Telemetry(boot1_telem), &mut wire_buf).unwrap(),
        );
        chunk2.extend_from_slice(
            encode_mcu_frame(
                &McuFrame::Hello(HelloFrame {
                    wire_version: WIRE_PROTOCOL_VERSION,
                    schema_hash: WIRE_SCHEMA_HASH,
                    build_id: 102,
                    session_nonce: 102,
                    last_arm_seq: None,
                }),
                &mut wire_buf,
            )
            .unwrap(),
        );
        mcu_side.write_all(&chunk2).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(handle.latest_telemetry(), None);
        assert_eq!(handle.latest_health().mcu_domain, None);
        assert_eq!(handle.latest_health().mcu_param_status, None);

        // Boot 2 emits fault telemetry, then Boot 3 sends Hello only -> clears back to None.
        let w_fault = encode_mcu_frame(&McuFrame::Telemetry(boot2_fault), &mut wire_buf).unwrap();
        mcu_side.write_all(w_fault).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(handle.latest_telemetry(), Some(boot2_fault));
        assert_eq!(handle.latest_health().mcu_domain, None);
        assert_eq!(
            handle.latest_health().mcu_param_status,
            Some(ParamLoadStatus::CorruptUnrecovered)
        );

        let w_hello3 = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame {
                wire_version: WIRE_PROTOCOL_VERSION,
                schema_hash: WIRE_SCHEMA_HASH,
                build_id: 103,
                session_nonce: 103,
                last_arm_seq: None,
            }),
            &mut wire_buf,
        )
        .unwrap();
        mcu_side.write_all(w_hello3).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(handle.latest_telemetry(), None);
        assert_eq!(handle.latest_health().mcu_domain, None);
        assert_eq!(handle.latest_health().mcu_param_status, None);

        // 7b. Coalesced and split [Telemetry(Loaded armed Rover @ 1_000_000 us), JointTelemetry(@ 1_000 us)]
        //     must clear chunk_telemetry, watch, and health while preserving the new-boot JointTelemetry
        //     and accepting a following new-boot Telemetry frame:
        let mut armed_rover =
            sample_mcu_telemetry(1_000_000, ControlAuthority::CompanionAutonomous, 0, 0);
        armed_rover.armed = true;
        armed_rover.domain = Some(VehicleDomain::Rover);
        armed_rover.param_status = ParamLoadStatus::Loaded;
        let jt_new = bbwire::JointTelemetry::from_physical(
            1_000,
            0x0FFF,
            &[0.25; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[0.0; bbwire::MAX_JOINTS],
            &[1.0; bbwire::MAX_JOINTS],
            &[1.5; bbwire::MAX_JOINTS],
            [16_400, 16_300],
            [32; bbwire::MAX_JOINTS],
            [0; bbwire::MAX_JOINTS],
        )
        .unwrap();
        let mut new_boot_telem = sample_mcu_telemetry(2_000, ControlAuthority::McuFailsafe, 0, 0);
        new_boot_telem.armed = false;
        new_boot_telem.domain = Some(VehicleDomain::Quadruped);
        new_boot_telem.param_status = ParamLoadStatus::Loaded;

        // Direct CompanionTrunkCore coalesced read check:
        let mut jt_core = CompanionTrunkCore::new(
            TrunkConfig::default().stale_timeout_us,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut coal_jt = Vec::new();
        coal_jt.extend_from_slice(
            encode_mcu_frame(&McuFrame::Telemetry(armed_rover), &mut wire_buf).unwrap(),
        );
        coal_jt.extend_from_slice(
            encode_mcu_frame(&McuFrame::JointTelemetry(jt_new), &mut wire_buf).unwrap(),
        );
        assert_eq!(jt_core.ingest_rx_bytes(10_000, &coal_jt), None);
        assert_eq!(jt_core.observe_state(10_000).telemetry, None);
        assert_eq!(jt_core.latest_joint_telemetry(), Some(jt_new));
        let jt_snap = jt_core.snapshot(10_000);
        assert_eq!(jt_snap.mcu_domain, None);
        assert_eq!(jt_snap.mcu_param_status, None);

        // Async handle: coalesced read + following new-boot telemetry + split read:
        let (comp_jt, mut mcu_jt) = tokio::io::duplex(4096);
        let (comp_jt_rx, comp_jt_tx) = tokio::io::split(comp_jt);
        let jt_handle =
            spawn_companion_trunk_io(comp_jt_rx, comp_jt_tx, TrunkConfig::default()).unwrap();

        mcu_jt.write_all(&coal_jt).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(jt_handle.latest_telemetry(), None);
        assert_eq!(jt_handle.latest_health().mcu_domain, None);
        assert_eq!(jt_handle.latest_health().mcu_param_status, None);
        assert_eq!(jt_handle.latest_joint_telemetry(), Some(jt_new));

        // Following new-boot Telemetry frame (uptime 2_000 >= 1_000) updates watch/health and keeps jt_new:
        let w_new_telem =
            encode_mcu_frame(&McuFrame::Telemetry(new_boot_telem), &mut wire_buf).unwrap();
        mcu_jt.write_all(w_new_telem).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(jt_handle.latest_telemetry(), Some(new_boot_telem));
        assert_eq!(
            jt_handle.latest_health().mcu_domain,
            Some(VehicleDomain::Quadruped)
        );
        assert_eq!(
            jt_handle.latest_health().mcu_param_status,
            Some(ParamLoadStatus::Loaded)
        );
        assert_eq!(jt_handle.latest_joint_telemetry(), Some(jt_new));

        // Split reads: Read 1 establishes armed Rover at 1_000_000 us, Read 2 regresses via JointTelemetry @ 1_000 us:
        let w_armed = encode_mcu_frame(&McuFrame::Telemetry(armed_rover), &mut wire_buf).unwrap();
        mcu_jt.write_all(w_armed).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(jt_handle.latest_telemetry(), Some(armed_rover));
        assert_eq!(
            jt_handle.latest_health().mcu_domain,
            Some(VehicleDomain::Rover)
        );

        let w_jt_only = encode_mcu_frame(&McuFrame::JointTelemetry(jt_new), &mut wire_buf).unwrap();
        mcu_jt.write_all(w_jt_only).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(jt_handle.latest_telemetry(), None);
        assert_eq!(jt_handle.latest_health().mcu_domain, None);
        assert_eq!(jt_handle.latest_health().mcu_param_status, None);
        assert_eq!(jt_handle.latest_joint_telemetry(), Some(jt_new));

        // New-boot telemetry after split regression also updates watch/health while keeping jt_new:
        let w_new_telem2 =
            encode_mcu_frame(&McuFrame::Telemetry(new_boot_telem), &mut wire_buf).unwrap();
        mcu_jt.write_all(w_new_telem2).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_eq!(jt_handle.latest_telemetry(), Some(new_boot_telem));
        assert_eq!(jt_handle.latest_joint_telemetry(), Some(jt_new));

        drop(mcu_jt);
        let _ = jt_handle.shutdown().await;

        drop(mcu_side);
        let _ = handle.shutdown().await;

        // 8. Async CompanionTrunkHandle watch + snapshot across a stale gap for a matched Pong
        //    regression inside the 20 ms cross-stream skew window (`500_010` vs prior Pong `512_010`
        //    and telemetry `510_000`) plus an advancing control (`1_512_010`), across both Loaded and
        //    Faulted starting states before any replacement Hello or Telemetry arrives:
        async fn next_companion_ping(
            mcu_rx: &mut tokio::io::ReadHalf<tokio::io::DuplexStream>,
            decoder: &mut bbwire::CompanionFrameDecoder,
        ) -> bbwire::PingFrame {
            let mut rx_buf = [0u8; 256];
            for _ in 0..32 {
                tokio::task::yield_now().await;
                if let Ok(Ok(n)) =
                    tokio::time::timeout(Duration::from_millis(5), mcu_rx.read(&mut rx_buf)).await
                {
                    for &b in &rx_buf[..n] {
                        if let Some(Ok(bbwire::CompanionFrame::Ping(ping))) = decoder.push_byte(b) {
                            return ping;
                        }
                    }
                } else {
                    tokio::time::advance(Duration::from_millis(10)).await;
                }
            }
            panic!("timed out waiting for CompanionFrame::Ping");
        }

        for (start_domain, start_status) in [
            (Some(VehicleDomain::Rover), ParamLoadStatus::Loaded),
            (None, ParamLoadStatus::CorruptUnrecovered),
        ] {
            for (next_t2, next_t3, should_clear) in [
                (500_000_u64, 500_010_u64, true),
                (1_512_000_u64, 1_512_010_u64, false),
            ] {
                let (comp_side, mcu_side) = tokio::io::duplex(4096);
                let (comp_rx, comp_tx) = tokio::io::split(comp_side);
                let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);
                let handle =
                    spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();
                let mut comp_dec = bbwire::CompanionFrameDecoder::new();

                let mut start_telem =
                    sample_mcu_telemetry(510_000, ControlAuthority::McuFailsafe, 0, 0);
                start_telem.domain = start_domain;
                start_telem.param_status = start_status;

                let mut init_chunk = Vec::new();
                init_chunk.extend_from_slice(
                    encode_mcu_frame(
                        &McuFrame::Hello(HelloFrame {
                            wire_version: WIRE_PROTOCOL_VERSION,
                            schema_hash: WIRE_SCHEMA_HASH,
                            build_id: 201,
                            session_nonce: 201,
                            last_arm_seq: None,
                        }),
                        &mut wire_buf,
                    )
                    .unwrap(),
                );
                init_chunk.extend_from_slice(
                    encode_mcu_frame(&McuFrame::Telemetry(start_telem), &mut wire_buf).unwrap(),
                );
                mcu_tx.write_all(&init_chunk).await.unwrap();

                let ping1 = next_companion_ping(&mut mcu_rx, &mut comp_dec).await;
                tokio::time::advance(Duration::from_micros(110)).await;
                let pong1 = encode_mcu_frame(
                    &McuFrame::Pong(PongFrame {
                        ping_seq: ping1.ping_seq,
                        t1_companion_tx_us: ping1.t1_companion_tx_us,
                        t2_mcu_rx_us: 512_000,
                        t3_mcu_tx_us: 512_010,
                    }),
                    &mut wire_buf,
                )
                .unwrap();
                mcu_tx.write_all(pong1).await.unwrap();
                for _ in 0..8 {
                    tokio::task::yield_now().await;
                }
                assert_eq!(handle.latest_telemetry(), Some(start_telem));
                let h_before = handle.latest_health();
                assert_eq!(h_before.state, LinkHealthState::Healthy);
                assert!(h_before.clock_locked);
                assert_eq!(h_before.mcu_domain, start_domain);
                assert_eq!(h_before.mcu_param_status, Some(start_status));

                // Silence across stale timeout (>200 ms): drain any companion pings without replying.
                let mut drain = [0u8; 512];
                for _ in 0..8 {
                    tokio::time::advance(Duration::from_millis(40)).await;
                    tokio::task::yield_now().await;
                    while let Ok(Ok(n)) =
                        tokio::time::timeout(Duration::from_millis(1), mcu_rx.read(&mut drain))
                            .await
                    {
                        if n == 0 {
                            break;
                        }
                        for &b in &drain[..n] {
                            let _ = comp_dec.push_byte(b);
                        }
                    }
                }
                let h_stale = handle.latest_health();
                assert_eq!(h_stale.state, LinkHealthState::Stale);
                assert!(!h_stale.clock_locked);
                assert_eq!(handle.latest_telemetry(), Some(start_telem));
                assert_eq!(h_stale.mcu_domain, start_domain);
                assert_eq!(h_stale.mcu_param_status, Some(start_status));

                // Reply to a fresh post-stale Ping with matching Pong only (no replacement Hello or Telemetry):
                let ping2 = next_companion_ping(&mut mcu_rx, &mut comp_dec).await;
                tokio::time::advance(Duration::from_micros(110)).await;
                let pong2 = encode_mcu_frame(
                    &McuFrame::Pong(PongFrame {
                        ping_seq: ping2.ping_seq,
                        t1_companion_tx_us: ping2.t1_companion_tx_us,
                        t2_mcu_rx_us: next_t2,
                        t3_mcu_tx_us: next_t3,
                    }),
                    &mut wire_buf,
                )
                .unwrap();
                mcu_tx.write_all(pong2).await.unwrap();
                for _ in 0..8 {
                    tokio::task::yield_now().await;
                }

                let h_after = handle.latest_health();
                assert_eq!(h_after.state, LinkHealthState::Healthy);
                assert!(h_after.clock_locked);
                if should_clear {
                    assert_eq!(handle.latest_telemetry(), None);
                    assert_eq!(h_after.mcu_domain, None);
                    assert_eq!(h_after.mcu_param_status, None);
                } else {
                    assert_eq!(handle.latest_telemetry(), Some(start_telem));
                    assert_eq!(h_after.mcu_domain, start_domain);
                    assert_eq!(h_after.mcu_param_status, Some(start_status));
                }

                drop(mcu_tx);
                drop(mcu_rx);
                let _ = handle.shutdown().await;
            }
        }
    }

    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[tokio::test(start_paused = true)]
    async fn stale_transition_and_write_timeout_purge_tx_queue_and_prepend_cobs_resync() {
        struct SimulatedKernelTxWriter {
            tx_fifo: Arc<Mutex<Vec<u8>>>,
            drain_sink: tokio::io::DuplexStream,
            cts_stalled: Arc<std::sync::atomic::AtomicBool>,
            fifo_only: Arc<std::sync::atomic::AtomicBool>,
        }

        impl AsyncWrite for SimulatedKernelTxWriter {
            fn poll_write(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                if self.cts_stalled.load(Ordering::Relaxed) {
                    return Poll::Pending;
                }
                if self.fifo_only.load(Ordering::Relaxed) {
                    self.tx_fifo.lock().unwrap().extend_from_slice(buf);
                    return Poll::Ready(Ok(buf.len()));
                }
                let mut drained = {
                    let mut guard = self.tx_fifo.lock().unwrap();
                    std::mem::take(&mut *guard)
                };
                drained.extend_from_slice(buf);
                match Pin::new(&mut self.drain_sink).poll_write(cx, &drained) {
                    Poll::Ready(Ok(n)) if n >= drained.len() => Poll::Ready(Ok(buf.len())),
                    other => other,
                }
            }

            fn poll_flush(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.drain_sink).poll_flush(cx)
            }

            fn poll_shutdown(
                mut self: Pin<&mut Self>,
                cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Pin::new(&mut self.drain_sink).poll_shutdown(cx)
            }
        }

        let boot = Instant::now();
        let (mut mcu_tx, comp_rx) = tokio::io::duplex(8192);
        let (comp_tx_sink, mut mcu_rx) = tokio::io::duplex(8192);

        let tx_fifo = Arc::new(Mutex::new(Vec::<u8>::new()));
        let cts_stalled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let fifo_only = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let discard_calls = Arc::new(AtomicU32::new(0));

        let writer = SimulatedKernelTxWriter {
            tx_fifo: Arc::clone(&tx_fifo),
            drain_sink: comp_tx_sink,
            cts_stalled: Arc::clone(&cts_stalled),
            fifo_only: Arc::clone(&fifo_only),
        };

        let discard_fifo = Arc::clone(&tx_fifo);
        let discard_counter = Arc::clone(&discard_calls);
        let cfg = TrunkConfig {
            ping_interval_us: 20_000,
            command_interval_us: 20_000,
            stale_timeout_us: 200_000,
            write_timeout_us: 5_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io_with_tx_discard(comp_rx, writer, cfg, move || {
            discard_fifo.lock().unwrap().clear();
            discard_counter.fetch_add(1, Ordering::Relaxed);
            Ok(())
        })
        .unwrap();

        let mut ep = McuTrunkEndpoint::<8>::new();
        ep.reseed_session_nonce(0x1122_3344);
        let mut rx_buf = [0u8; 512];
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Deliver startup MCU Hello first, then exchange Ping/Pong + Telemetry so trunk reaches `Healthy` (`clock_locked == true`).
        let hlen = ep.encode_hello(0, &mut wire_buf).unwrap().len();
        mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
        for _ in 0..8 {
            if handle.latest_health().rx_hello_frames >= 1 {
                break;
            }
            tokio::task::yield_now().await;
        }
        for _ in 0..8 {
            if handle.latest_health().clock_locked {
                break;
            }
            tokio::time::advance(Duration::from_millis(20)).await;
            tokio::task::yield_now().await;
            let n = mcu_rx.read(&mut rx_buf).await.unwrap();
            let now_us = compute_mcu_us(boot, 0);
            let _ = ep.ingest_rx_bytes(now_us, &rx_buf[..n]);
            while ep.has_pending_pong() {
                let tx_us = compute_mcu_us(boot, 0);
                let len = ep
                    .encode_next_pong(tx_us, &mut wire_buf)
                    .unwrap()
                    .unwrap()
                    .len();
                mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
            }
            tokio::task::yield_now().await;
        }
        let now_us = compute_mcu_us(boot, 0);
        let telem = sample_mcu_telemetry(now_us, ControlAuthority::McuFailsafe, 0, 0);
        if let (Some(slice), _) = ep
            .encode_next_outbound(now_us, Some(telem), &mut wire_buf)
            .unwrap()
        {
            let len = slice.len();
            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
        }
        for _ in 0..8 {
            if handle.latest_health().state == LinkHealthState::Healthy {
                break;
            }
            tokio::time::advance(Duration::from_millis(2)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);
        assert_eq!(discard_calls.load(Ordering::Relaxed), 0);

        // 2. Simulate cable unplug where OS tty buffers TX bytes locally (`fifo_only = true`) while
        //    MCU goes silent. Stage `HoldPosition` before `Stale` so a command sits in `tx_fifo`.
        fifo_only.store(true, Ordering::Relaxed);
        assert!(handle.set_command_mode(CompanionMode::HoldPosition));
        tokio::time::advance(Duration::from_millis(25)).await;
        tokio::task::yield_now().await;
        assert!(!tx_fifo.lock().unwrap().is_empty());
        assert_eq!(discard_calls.load(Ordering::Relaxed), 0);

        // Advance past `200 ms` `stale_timeout_us`: transition to `Stale` MUST purge `tx_fifo`
        // before writing the post-stale Ping (prepending `0x00`) and NOT re-fire while `Stale`.
        for _ in 0..10 {
            tokio::time::advance(Duration::from_millis(25)).await;
            tokio::task::yield_now().await;
            if handle.latest_health().state == LinkHealthState::Stale {
                break;
            }
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Stale);
        assert_eq!(discard_calls.load(Ordering::Relaxed), 1);
        {
            let queued_after_stale = tx_fifo.lock().unwrap().clone();
            assert!(
                queued_after_stale.starts_with(&COBS_ABORT_RESYNC),
                "first frame emitted after Stale TX purge must prepend COBS_ABORT_RESYNC overflow padding + 0x00"
            );
            for raw_frame in queued_after_stale[COBS_ABORT_RESYNC.len()..].split(|&b| b == 0x00) {
                if raw_frame.is_empty() {
                    continue;
                }
                let mut cobs_frame = raw_frame.to_vec();
                cobs_frame.push(0x00);
                let decoded = decode_companion_frame(&mut cobs_frame).unwrap();
                assert!(
                    !matches!(decoded, CompanionFrame::Command(_)),
                    "pre-blackout CompanionCommand must be purged from tx_fifo on Stale entry"
                );
            }
        }

        // Additional ticks while remaining `Stale` do not re-trigger the `Stale`-entry purge.
        tokio::time::advance(Duration::from_millis(40)).await;
        tokio::task::yield_now().await;
        assert_eq!(discard_calls.load(Ordering::Relaxed), 1);

        // 3. Reconnect wire (`fifo_only = false`), recover to `Healthy`, then verify a second
        //    `Stale` outage triggers `on_tx_discard` again (`was_stale` reset on recovery), and a
        //    `WriteOutcome::TimedOut` stall ALSO invokes `on_tx_discard`.
        fifo_only.store(false, Ordering::Relaxed);
        tokio::time::advance(Duration::from_millis(25)).await;
        tokio::task::yield_now().await;
        let n_rec = mcu_rx.read(&mut rx_buf).await.unwrap();
        let rec_us = compute_mcu_us(boot, 0);
        let _ = ep.ingest_rx_bytes(rec_us, &rx_buf[..n_rec]);
        while ep.has_pending_pong() {
            let tx_us = compute_mcu_us(boot, 0);
            let len = ep
                .encode_next_pong(tx_us, &mut wire_buf)
                .unwrap()
                .unwrap()
                .len();
            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
        }
        let telem_rec = sample_mcu_telemetry(rec_us, ControlAuthority::McuFailsafe, 0, 0);
        if let (Some(slice), _) = ep
            .encode_next_outbound(rec_us, Some(telem_rec), &mut wire_buf)
            .unwrap()
        {
            let len = slice.len();
            mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
        }
        for _ in 0..8 {
            if handle.latest_health().state == LinkHealthState::Healthy {
                break;
            }
            tokio::time::advance(Duration::from_millis(5)).await;
            tokio::task::yield_now().await;
        }
        assert_eq!(handle.latest_health().state, LinkHealthState::Healthy);

        // Stall `CTS` (`Poll::Pending` past `5 ms` `write_timeout_us`): `WriteOutcome::TimedOut`
        // invokes `on_tx_discard` across Ping, Hello, and Command writes.
        let before_timeout_discards = discard_calls.load(Ordering::Relaxed);
        cts_stalled.store(true, Ordering::Relaxed);
        assert!(handle.set_command_mode(CompanionMode::HoldPosition));
        for _ in 0..8 {
            tokio::time::advance(Duration::from_millis(10)).await;
            tokio::task::yield_now().await;
        }
        assert!(handle.latest_health().tx_write_timeouts >= 2);
        assert!(discard_calls.load(Ordering::Relaxed) >= before_timeout_discards + 2);

        let _ = handle.shutdown().await;
    }

    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[cfg(unix)]
    #[tokio::test]
    async fn unix_pty_exclusive_lock_tx_clear_and_bench_hold_gate3_failsafe() {
        // 1. OS-level exclusive tty lock (`TIOCEXCL` + `flock` via `enforce_exclusive_serial_stream`
        //    / `open_serial_trunk`) rejects concurrent locks and opens on a real Unix pty.
        let (mut master_a, mut slave_a) = SerialStream::pair().unwrap();
        let pty_path_a =
            SerialPort::name(&slave_a).expect("Unix pty slave must expose device path");
        slave_a.set_exclusive(false).unwrap();
        assert!(!slave_a.exclusive());

        {
            let conflicting_holder = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(&pty_path_a)
                .unwrap();
            conflicting_holder.try_lock_shared().unwrap();
            let lock_err = enforce_exclusive_serial_stream(&mut slave_a);
            assert!(matches!(lock_err, Err(TrunkError::SerialOpen(_))));
        }

        enforce_exclusive_serial_stream(&mut slave_a).unwrap();
        assert!(slave_a.exclusive());

        if let Ok(second_file) = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&pty_path_a)
        {
            assert!(
                second_file.try_lock().is_err(),
                "exclusive lock on {pty_path_a} must block concurrent OS flock acquisition"
            );
        }
        let second_trunk_open = open_serial_trunk(&TrunkConfig {
            serial_port: pty_path_a.clone(),
            ..TrunkConfig::default()
        });
        // The lock, not a line-speed failure, must be what refuses the second open.
        assert!(matches!(
            second_trunk_open,
            Err(TrunkError::SerialOpen(ref e)) if e.kind() == tokio_serial::ErrorKind::NoDevice
        ));

        // 2. Default passive `drive_trunk_until_exit` (`bench_hold: false`) over `spawn_serial_trunk_stream`
        //    locks `ClockSync` (`healthy == true`) while keeping `tx_commands_sent == 0` and MCU in
        //    initial `McuFailsafe` (`failsafe_count == 0`).
        let passive_cfg = TrunkConfig {
            serial_port: pty_path_a,
            ping_interval_us: 10_000,
            command_interval_us: 20_000,
            duration_ms: Some(120),
            bench_hold: false,
            ..TrunkConfig::default()
        };
        let passive_handle = spawn_serial_trunk_stream(slave_a, passive_cfg.clone()).unwrap();
        assert!(!passive_handle.bench_hold());

        let boot_a = Instant::now();
        let (stop_a_tx, mut stop_a_rx) = watch::channel(false);
        let mcu_passive = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            ep.reseed_session_nonce(0xCAFE_1234);
            let mut mux = CommandMux::new();
            let mut rx_buf = [0u8; 512];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut tick = tokio::time::interval(Duration::from_millis(10));
            tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
            loop {
                tokio::select! {
                    biased;
                    _ = stop_a_rx.changed() => break,
                    res = master_a.read(&mut rx_buf) => {
                        let Ok(n) = res else { break; };
                        if n == 0 { break; }
                        let now_us = compute_mcu_us(boot_a, 0);
                        let outcome = ep.ingest_rx_bytes(now_us, &rx_buf[..n]);
                        if let Some((cmd_us, cmd)) = outcome.latest_command {
                            mux.update_companion_command(cmd_us, cmd);
                        }
                        while ep.has_pending_pong() {
                            let tx_us = compute_mcu_us(boot_a, 0);
                            let len = ep.encode_next_pong(tx_us, &mut wire_buf).unwrap().unwrap().len();
                            let _ = master_a.write_all(&wire_buf[..len]).await;
                        }
                    }
                    _ = tick.tick() => {
                        let now_us = compute_mcu_us(boot_a, 0);
                        let mux_out = mux.step(now_us);
                        let telem = sample_mcu_telemetry(
                            now_us,
                            mux_out.authority(),
                            mux.transitions().to_mcu_failsafe,
                            ep.crc_error_count(),
                        );
                        if let (Some(slice), _) = ep.encode_next_outbound(now_us, Some(telem), &mut wire_buf).unwrap() {
                            let len = slice.len();
                            let _ = master_a.write_all(&wire_buf[..len]).await;
                        }
                    }
                }
            }
            mux.transitions().to_mcu_failsafe
        });

        let passive_out = drive_trunk_until_exit(passive_handle, passive_cfg.duration_ms).await;
        let _ = stop_a_tx.send(true);
        let passive_fs = mcu_passive.await.unwrap();
        assert!(passive_out.healthy);
        assert_eq!(passive_out.snapshot.tx_commands_sent, 0);
        assert_eq!(passive_fs, 0);

        // 3. Opt-in `--bench-hold` (`bench_hold: true`) over a real Unix pty pair stages `50 Hz`
        //    `HoldPosition` (`P4 -> P3`), survives a `260 ms` (`> 200 ms`) blackout with OS tty
        //    `ClearBuffer::Output` (`tcflush`) + `0x00` resync (`P3 -> P4`, `failsafe_count == 1`),
        //    and recovers to `Healthy` (`P4 -> P3`) before exiting cleanly.
        let (mut master_b, mut slave_b) = SerialStream::pair().unwrap();
        let pty_path_b = SerialPort::name(&slave_b).unwrap();
        enforce_exclusive_serial_stream(&mut slave_b).unwrap();

        let hold_cfg = TrunkConfig {
            serial_port: pty_path_b,
            ping_interval_us: 10_000,
            command_interval_us: 20_000,
            stale_timeout_us: 200_000,
            duration_ms: Some(680),
            bench_hold: true,
            ..TrunkConfig::default()
        };
        let hold_handle = spawn_serial_trunk_stream(slave_b, hold_cfg.clone()).unwrap();
        assert!(hold_handle.bench_hold());

        let boot_b = Instant::now();
        let (stop_b_tx, mut stop_b_rx) = watch::channel(false);
        let mcu_hold = tokio::spawn(async move {
            let mut ep = McuTrunkEndpoint::<8>::new();
            ep.reseed_session_nonce(0xBEEF_5678);
            let mut mux = CommandMux::new();
            let mut rx_buf = [0u8; 512];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut tick = tokio::time::interval(Duration::from_millis(10));
            tick.set_missed_tick_behavior(MissedTickBehavior::Skip);
            let mut saw_p3_before_blackout = false;
            let mut saw_p3_after_blackout = false;

            loop {
                let elapsed_ms = boot_b.elapsed().as_millis();
                let cable_unplugged = (150..410).contains(&elapsed_ms);

                tokio::select! {
                    biased;
                    _ = stop_b_rx.changed() => break,
                    res = master_b.read(&mut rx_buf), if !cable_unplugged => {
                        let Ok(n) = res else { break; };
                        if n == 0 { break; }
                        let now_us = compute_mcu_us(boot_b, 0);
                        let outcome = ep.ingest_rx_bytes(now_us, &rx_buf[..n]);
                        if let Some((cmd_us, cmd)) = outcome.latest_command {
                            assert_eq!(cmd.mode, CompanionMode::HoldPosition);
                            mux.update_companion_command(cmd_us, cmd);
                        }
                        while ep.has_pending_pong() {
                            let tx_us = compute_mcu_us(boot_b, 0);
                            let len = ep.encode_next_pong(tx_us, &mut wire_buf).unwrap().unwrap().len();
                            let _ = master_b.write_all(&wire_buf[..len]).await;
                        }
                    }
                    _ = tick.tick() => {
                        let now_us = compute_mcu_us(boot_b, 0);
                        let mux_out = mux.step(now_us);
                        assert!(!mux_out.safe_envelope().is_armed(), "--bench-hold must remain disarmed");
                        if mux_out.authority() == ControlAuthority::CompanionAutonomous {
                            if elapsed_ms < 150 {
                                saw_p3_before_blackout = true;
                            } else if elapsed_ms >= 410 {
                                saw_p3_after_blackout = true;
                            }
                        }
                        if !cable_unplugged {
                            let telem = sample_mcu_telemetry(
                                now_us,
                                mux_out.authority(),
                                mux.transitions().to_mcu_failsafe,
                                ep.crc_error_count(),
                            );
                            if let (Some(slice), _) = ep.encode_next_outbound(now_us, Some(telem), &mut wire_buf).unwrap() {
                                let len = slice.len();
                                let _ = master_b.write_all(&wire_buf[..len]).await;
                            }
                        }
                    }
                }
            }
            (
                saw_p3_before_blackout,
                saw_p3_after_blackout,
                mux.transitions().to_mcu_failsafe,
            )
        });

        let hold_out = drive_trunk_until_exit(hold_handle, hold_cfg.duration_ms).await;
        let _ = stop_b_tx.send(true);
        let (saw_p3_pre, saw_p3_post, final_fs) = mcu_hold.await.unwrap();

        assert!(
            saw_p3_pre,
            "--bench-hold must establish P3 CompanionAutonomous before blackout"
        );
        assert!(
            saw_p3_post,
            "--bench-hold must re-establish P3 CompanionAutonomous after reconnect"
        );
        assert_eq!(
            final_fs, 1,
            "single >200 ms blackout from P3 must increment failsafe_count by +1"
        );
        assert!(hold_out.healthy);
        assert!(
            (4..=36).contains(&hold_out.snapshot.tx_commands_sent),
            "--bench-hold over 680 ms must remain bounded by 50 Hz ticks, got {}",
            hold_out.snapshot.tx_commands_sent
        );
        assert_eq!(hold_out.snapshot.mcu_failsafe_count, 1);
    }

    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[tokio::test(start_paused = true)]
    async fn bench_hold_rate_bounds_short_reconnect_purge_and_discard_errors_fail_closed() {
        use std::sync::atomic::AtomicBool;

        // 1. `bench_hold: true` in unlocked idle (`clock_locked == false`) stages zero commands,
        //    and under high-rate (`2 ms`) health updates while locked bounds commands strictly to
        //    the `20 ms` (`50 Hz`) ticker and clears staged mode once on loss of lock.
        {
            let (_mcu_idle_tx, comp_idle_rx) = tokio::io::duplex(4096);
            let (comp_idle_tx, mut mcu_idle_rx) = tokio::io::duplex(4096);
            let idle_cfg = TrunkConfig {
                ping_interval_us: 25_000,
                command_interval_us: 20_000,
                duration_ms: Some(120),
                bench_hold: true,
                ..TrunkConfig::default()
            };
            let idle_handle =
                spawn_companion_trunk_io(comp_idle_rx, comp_idle_tx, idle_cfg.clone()).unwrap();
            let idle_drain = tokio::spawn(async move {
                let mut sink = [0u8; 256];
                while let Ok(n) = mcu_idle_rx.read(&mut sink).await {
                    if n == 0 {
                        break;
                    }
                }
            });
            let idle_out = drive_trunk_until_exit(idle_handle, idle_cfg.duration_ms).await;
            let _ = idle_drain.await;
            assert!(!idle_out.healthy);
            assert_eq!(idle_out.snapshot.tx_commands_sent, 0);
        }

        {
            let boot = Instant::now();
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(16384);
            let (comp_tx, mut mcu_rx) = tokio::io::duplex(16384);
            let hold_cfg = TrunkConfig {
                ping_interval_us: 20_000,
                command_interval_us: 20_000,
                stale_timeout_us: 200_000,
                duration_ms: Some(460),
                bench_hold: true,
                ..TrunkConfig::default()
            };
            let hold_handle = spawn_companion_trunk_io(comp_rx, comp_tx, hold_cfg.clone()).unwrap();
            let mode_spy = hold_handle.cmd.mode_tx.subscribe();

            let mcu_peer = tokio::spawn(async move {
                let mut ep = McuTrunkEndpoint::<8>::new();
                ep.reseed_session_nonce(0x4455_6677);
                let mut rx_buf = [0u8; 512];
                let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
                // Publish telemetry every `2 ms` (`500 Hz`) for the first `200 ms`, then go silent
                // for `260 ms` so `clock_locked` transitions `true -> false` (`Stale`).
                let mut fast_telem = tokio::time::interval(Duration::from_millis(2));
                fast_telem.set_missed_tick_behavior(MissedTickBehavior::Skip);
                loop {
                    let elapsed_ms = boot.elapsed().as_millis();
                    let silent = elapsed_ms >= 200;
                    tokio::select! {
                        biased;
                        res = mcu_rx.read(&mut rx_buf) => {
                            let Ok(n) = res else { break; };
                            if n == 0 { break; }
                            if !silent {
                                let now_us = compute_mcu_us(boot, 0);
                                let _ = ep.ingest_rx_bytes(now_us, &rx_buf[..n]);
                                while ep.has_pending_pong() {
                                    let tx_us = compute_mcu_us(boot, 0);
                                    let len = ep.encode_next_pong(tx_us, &mut wire_buf).unwrap().unwrap().len();
                                    if mcu_tx.write_all(&wire_buf[..len]).await.is_err() {
                                        return;
                                    }
                                }
                            }
                        }
                        _ = fast_telem.tick(), if !silent => {
                            let now_us = compute_mcu_us(boot, 0);
                            let telem = sample_mcu_telemetry(now_us, ControlAuthority::CompanionAutonomous, 0, 0);
                            if let (Some(slice), _) = ep.encode_next_outbound(now_us, Some(telem), &mut wire_buf).unwrap() {
                                let len = slice.len();
                                if mcu_tx.write_all(&wire_buf[..len]).await.is_err() {
                                    return;
                                }
                            }
                        }
                    }
                }
            });

            let out = drive_trunk_until_exit(hold_handle, hold_cfg.duration_ms).await;
            let _ = mcu_peer.await;
            // Locked during `[0..400 ms]` (`200 ms` active + `200 ms` `stale_timeout_us`) at
            // `20 ms` (`50 Hz`) intervals -> ~20 commands despite ~100 health updates!
            assert!(
                (19..=21).contains(&out.snapshot.tx_commands_sent),
                "500 Hz health updates must not trigger command spin; sent={}",
                out.snapshot.tx_commands_sent
            );
            assert!(
                mode_spy.borrow().is_none(),
                "loss of ClockSync lock must clear staged HoldPosition mode"
            );
        }

        // 2. Short reconnect between writer ticks (`202 ms` apart under default `25 ms` ping &
        //    `200 ms` stale intervals) latches `pending_stale_tx_purge`, fires `on_tx_discard`
        //    once, and prepends `0x00` COBS resync delimiter to the next write.
        {
            struct FifoWriter {
                fifo: Arc<Mutex<Vec<u8>>>,
            }
            impl AsyncWrite for FifoWriter {
                fn poll_write(
                    self: Pin<&mut Self>,
                    _cx: &mut Context<'_>,
                    buf: &[u8],
                ) -> Poll<std::io::Result<usize>> {
                    self.fifo.lock().unwrap().extend_from_slice(buf);
                    Poll::Ready(Ok(buf.len()))
                }
                fn poll_flush(
                    self: Pin<&mut Self>,
                    _cx: &mut Context<'_>,
                ) -> Poll<std::io::Result<()>> {
                    Poll::Ready(Ok(()))
                }
                fn poll_shutdown(
                    self: Pin<&mut Self>,
                    _cx: &mut Context<'_>,
                ) -> Poll<std::io::Result<()>> {
                    Poll::Ready(Ok(()))
                }
            }

            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let fifo = Arc::new(Mutex::new(Vec::<u8>::new()));
            let discard_fifo = Arc::clone(&fifo);
            let discard_calls = Arc::new(AtomicU32::new(0));
            let discard_counter = Arc::clone(&discard_calls);

            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                FifoWriter {
                    fifo: Arc::clone(&fifo),
                },
                TrunkConfig::default(),
                move || {
                    discard_fifo.lock().unwrap().clear();
                    discard_counter.fetch_add(1, Ordering::Relaxed);
                    Ok(())
                },
            )
            .unwrap();

            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let hello = McuFrame::Hello(HelloFrame::current(0xABCD_0001));
            let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();

            // First Hello at `t = 0`:
            mcu_tx.write_all(&wire_buf[..hello_len]).await.unwrap();
            tokio::task::yield_now().await;
            for _ in 0..10 {
                tokio::time::advance(Duration::from_millis(20)).await;
                tokio::task::yield_now().await;
            }
            // Advance `+2 ms` to `t = 202 ms` (strictly between `200 ms` and `220 ms` writer ticks):
            tokio::time::advance(Duration::from_millis(2)).await;
            tokio::task::yield_now().await;
            assert_eq!(discard_calls.load(Ordering::Relaxed), 0);
            assert!(!fifo.lock().unwrap().is_empty());

            // Second Hello at `t = 202 ms` (between the `200 ms` and `220 ms` writer ticks!):
            mcu_tx.write_all(&wire_buf[..hello_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert_eq!(
                discard_calls.load(Ordering::Relaxed),
                1,
                "reader wakeup must service pending stale TX purge immediately at 202 ms before next writer tick"
            );
            tokio::time::advance(Duration::from_millis(40)).await;
            tokio::task::yield_now().await;

            let snap = handle.latest_health();
            assert_eq!(snap.rx_hello_frames, 2);
            assert_eq!(discard_calls.load(Ordering::Relaxed), 1);
            let post_purge_bytes = fifo.lock().unwrap().clone();
            assert!(
                post_purge_bytes.starts_with(&COBS_ABORT_RESYNC),
                "next outbound frame after 202 ms short-reconnect purge must start with COBS_ABORT_RESYNC"
            );
            let _ = handle.shutdown().await;
        }

        // 3. Failed OS purge (`on_tx_discard -> Err`) on `Stale` entry AND on `TimedOut` stops
        //    further writes immediately and surfaces `transport_closed == true` (`healthy == false`).
        {
            struct StallableWriter {
                writes: Arc<AtomicU32>,
                stall: Arc<AtomicBool>,
            }
            impl AsyncWrite for StallableWriter {
                fn poll_write(
                    self: Pin<&mut Self>,
                    _cx: &mut Context<'_>,
                    buf: &[u8],
                ) -> Poll<std::io::Result<usize>> {
                    if self.stall.load(Ordering::Relaxed) {
                        Poll::Pending
                    } else {
                        self.writes.fetch_add(1, Ordering::Relaxed);
                        Poll::Ready(Ok(buf.len()))
                    }
                }
                fn poll_flush(
                    self: Pin<&mut Self>,
                    _cx: &mut Context<'_>,
                ) -> Poll<std::io::Result<()>> {
                    Poll::Ready(Ok(()))
                }
                fn poll_shutdown(
                    self: Pin<&mut Self>,
                    _cx: &mut Context<'_>,
                ) -> Poll<std::io::Result<()>> {
                    Poll::Ready(Ok(()))
                }
            }

            // 3a. Discard error on `Stale` entry:
            let (mut mcu_tx_a, comp_rx_a) = tokio::io::duplex(4096);
            let writes_a = Arc::new(AtomicU32::new(0));
            let stall_a = Arc::new(AtomicBool::new(false));
            let handle_a = spawn_companion_trunk_io_with_tx_discard(
                comp_rx_a,
                StallableWriter {
                    writes: Arc::clone(&writes_a),
                    stall: Arc::clone(&stall_a),
                },
                TrunkConfig::default(),
                || Err(std::io::Error::other("simulated tcflush failure on stale")),
            )
            .unwrap();
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let hello = McuFrame::Hello(HelloFrame::current(0x9988_7766));
            let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();
            mcu_tx_a.write_all(&wire_buf[..hello_len]).await.unwrap();

            let out_a = drive_trunk_until_exit(handle_a, Some(500)).await;
            let writes_at_close = writes_a.load(Ordering::Relaxed);
            tokio::time::advance(Duration::from_millis(100)).await;
            tokio::task::yield_now().await;
            assert!(!out_a.healthy);
            assert!(
                out_a.snapshot.transport_closed,
                "failed TX purge on Stale entry must close transport visibly"
            );
            assert_eq!(
                writes_a.load(Ordering::Relaxed),
                writes_at_close,
                "writer must emit zero further bytes after failed Stale TX purge"
            );

            // 3b. Discard error on `WriteOutcome::TimedOut`:
            let (_mcu_tx_b, comp_rx_b) = tokio::io::duplex(4096);
            let writes_b = Arc::new(AtomicU32::new(0));
            let stall_b = Arc::new(AtomicBool::new(true));
            let handle_b = spawn_companion_trunk_io_with_tx_discard(
                comp_rx_b,
                StallableWriter {
                    writes: Arc::clone(&writes_b),
                    stall: Arc::clone(&stall_b),
                },
                TrunkConfig {
                    write_timeout_us: 5_000,
                    ..TrunkConfig::default()
                },
                || {
                    Err(std::io::Error::other(
                        "simulated tcflush failure on timeout",
                    ))
                },
            )
            .unwrap();
            let out_b = drive_trunk_until_exit(handle_b, Some(500)).await;
            assert!(!out_b.healthy);
            assert!(
                out_b.snapshot.transport_closed,
                "failed TX purge on write timeout must close transport visibly"
            );
            assert_eq!(out_b.snapshot.tx_write_timeouts, 1);
            assert_eq!(writes_b.load(Ordering::Relaxed), 0);
        }
    }

    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[tokio::test]
    async fn shared_serial_half_delegates_flush_and_shutdown() {
        #[derive(Default)]
        struct SpyWriter {
            flushed: bool,
            shut_down: bool,
        }

        impl AsyncWrite for SpyWriter {
            fn poll_write(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                Poll::Ready(Ok(buf.len()))
            }

            fn poll_flush(
                mut self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                self.flushed = true;
                Poll::Ready(Ok(()))
            }

            fn poll_shutdown(
                mut self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                self.shut_down = true;
                Poll::Ready(Ok(()))
            }
        }

        let inner = Arc::new(Mutex::new(SpyWriter::default()));
        let mut half = SharedSerialHalf(Arc::clone(&inner));
        half.flush().await.unwrap();
        half.shutdown().await.unwrap();
        let state = inner.lock().unwrap();
        assert!(state.flushed);
        assert!(state.shut_down);
    }

    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[tokio::test(start_paused = true)]
    async fn pending_write_cancelled_on_stale_reconnect_before_tty_unblocks_and_preserves_healthy_refresh()
     {
        use std::sync::atomic::AtomicBool;
        use std::task::Waker;

        #[derive(Default)]
        struct TtySimState {
            blocked: bool,
            prefix_allowance: usize,
            writes_allowed_before_block: usize,
            pending_polls: u32,
            kernel_tx_fifo: Vec<u8>,
            wire_bytes: Vec<u8>,
            events: Vec<&'static str>,
            waker: Option<Waker>,
        }

        #[derive(Clone)]
        struct BackpressuredTtyWriter(Arc<Mutex<TtySimState>>);

        impl BackpressuredTtyWriter {
            fn new() -> Self {
                Self(Arc::new(Mutex::new(TtySimState::default())))
            }

            fn block_with_prefix(&self, prefix_allowance: usize) {
                let mut g = self.0.lock().unwrap();
                g.blocked = true;
                g.prefix_allowance = prefix_allowance;
                g.writes_allowed_before_block = 0;
                g.pending_polls = 0;
            }

            fn block_after_writes(&self, writes_allowed: usize) {
                let mut g = self.0.lock().unwrap();
                g.blocked = true;
                g.prefix_allowance = 0;
                g.writes_allowed_before_block = writes_allowed;
                g.pending_polls = 0;
            }

            fn release(&self) {
                let waker = {
                    let mut g = self.0.lock().unwrap();
                    g.blocked = false;
                    g.prefix_allowance = 0;
                    g.writes_allowed_before_block = 0;
                    let drained = std::mem::take(&mut g.kernel_tx_fifo);
                    if !drained.is_empty() {
                        g.wire_bytes.extend_from_slice(&drained);
                        g.events.push("tty_fifo_drained");
                    }
                    g.waker.take()
                };
                if let Some(w) = waker {
                    w.wake();
                }
            }

            fn clear_wire_and_events(&self) {
                let mut g = self.0.lock().unwrap();
                g.wire_bytes.clear();
                g.events.clear();
            }

            fn pending_polls(&self) -> u32 {
                self.0.lock().unwrap().pending_polls
            }

            fn record_event(&self, ev: &'static str) {
                self.0.lock().unwrap().events.push(ev);
            }

            fn discard_kernel_tx(&self) {
                let mut g = self.0.lock().unwrap();
                g.kernel_tx_fifo.clear();
                g.events.push("purged");
            }

            fn take_wire_bytes(&self) -> Vec<u8> {
                std::mem::take(&mut self.0.lock().unwrap().wire_bytes)
            }

            fn events(&self) -> Vec<&'static str> {
                self.0.lock().unwrap().events.clone()
            }

            fn queued_fifo_len(&self) -> usize {
                self.0.lock().unwrap().kernel_tx_fifo.len()
            }
        }

        impl AsyncWrite for BackpressuredTtyWriter {
            fn poll_write(
                self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                let mut g = self.0.lock().unwrap();
                if g.blocked {
                    if g.writes_allowed_before_block > 0 {
                        g.writes_allowed_before_block -= 1;
                        g.wire_bytes.extend_from_slice(buf);
                        g.events.push("wire_write");
                        return Poll::Ready(Ok(buf.len()));
                    }
                    if g.prefix_allowance > 0 && !buf.is_empty() {
                        let take = g.prefix_allowance.min(buf.len());
                        g.prefix_allowance -= take;
                        g.kernel_tx_fifo.extend_from_slice(&buf[..take]);
                        g.events.push("partial_prefix_queued");
                        return Poll::Ready(Ok(take));
                    }
                    g.pending_polls = g.pending_polls.saturating_add(1);
                    g.waker = Some(cx.waker().clone());
                    Poll::Pending
                } else {
                    g.wire_bytes.extend_from_slice(buf);
                    g.events.push("wire_write");
                    Poll::Ready(Ok(buf.len()))
                }
            }

            fn poll_flush(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }

            fn poll_shutdown(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
        }

        fn decode_outbound_companion_frames(bytes: &[u8]) -> (Vec<CompanionFrame>, u32) {
            let mut frames = Vec::new();
            let mut non_empty_errors = 0u32;
            for chunk in bytes.split(|&b| b == 0x00) {
                if chunk.is_empty() {
                    continue;
                }
                let mut framed = chunk.to_vec();
                framed.push(0x00);
                match decode_companion_frame(&framed) {
                    Ok(frame) => frames.push(frame),
                    Err(_) => non_empty_errors = non_empty_errors.saturating_add(1),
                }
            }
            (frames, non_empty_errors)
        }

        // 1a. Codex exact reproduction (both 0-byte stall and 5-byte partial-prefix stall):
        //     Lock with Pong -> advance 195 ms -> stage HoldPosition & hit Poll::Pending ->
        //     advance 7 ms (202 ms) -> receive Hello & observe !clock_locked -> release write
        //     before its 25 ms write_timeout -> old HoldPosition NEVER completes (`tx_commands_sent == 0`,
        //     `tx_write_timeouts == 0`), TX purge runs before post-reconnect frames with leading `0x00`,
        //     and a fresh Pong re-locks and delivers HoldPosition cleanly.
        for prefix_allowance in [0usize, 5usize] {
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let tty = BackpressuredTtyWriter::new();
            let discard_tty = tty.clone();
            let discard_calls = Arc::new(AtomicU32::new(0));
            let discard_counter = Arc::clone(&discard_calls);

            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                tty.clone(),
                TrunkConfig {
                    write_timeout_us: 25_000,
                    ..TrunkConfig::default()
                },
                move || {
                    discard_tty.discard_kernel_tx();
                    discard_counter.fetch_add(1, Ordering::Relaxed);
                    Ok(())
                },
            )
            .unwrap();

            // Identify MCU boot via Hello first, then advance one ping period and lock ClockSync with Pong:
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let init_hello = McuFrame::Hello(HelloFrame::current(0xCAFE_2020));
            let init_hello_len = encode_mcu_frame(&init_hello, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..init_hello_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let _ = tty.take_wire_bytes();
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let init_bytes = tty.take_wire_bytes();
            let (init_frames, init_errs) = decode_outbound_companion_frames(&init_bytes);
            assert_eq!(init_errs, 0);
            let first_ping = init_frames
                .iter()
                .rev()
                .find_map(|f| match f {
                    CompanionFrame::Ping(p) => Some(*p),
                    _ => None,
                })
                .expect("expected post-Hello Ping");

            tokio::time::advance(Duration::from_millis(1)).await;
            let pong = McuFrame::Pong(PongFrame {
                ping_seq: first_ping.ping_seq,
                t1_companion_tx_us: first_ping.t1_companion_tx_us,
                t2_mcu_rx_us: 500_000,
                t3_mcu_tx_us: 500_050,
            });
            let pong_len = encode_mcu_frame(&pong, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..pong_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(handle.latest_health().clock_locked);

            // Advance 195 ms after Pong receipt (still healthy, <= 200 ms):
            tokio::time::advance(Duration::from_millis(195)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(handle.latest_health().clock_locked);
            tty.clear_wire_and_events();

            // Backpressure tty, stage HoldPosition, and wait for Poll::Pending:
            tty.block_with_prefix(prefix_allowance);
            assert!(handle.set_command_mode(CompanionMode::HoldPosition));
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert!(
                tty.pending_polls() >= 1,
                "expected HoldPosition write to be blocked in Poll::Pending (prefix={prefix_allowance})"
            );
            assert_eq!(handle.latest_health().tx_commands_sent, 0);

            // Advance 7 ms (202 ms since Pong, < 25 ms write_timeout), send Hello, and wait for
            // reader to count Hello and report loss of lock:
            tokio::time::advance(Duration::from_millis(7)).await;
            let hello = McuFrame::Hello(HelloFrame::current(0xCAFE_2020));
            let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..hello_len]).await.unwrap();
            for _ in 0..10 {
                tokio::task::yield_now().await;
            }
            let snap_reconnect = handle.latest_health();
            assert!(snap_reconnect.rx_hello_frames >= 1);
            assert!(!snap_reconnect.clock_locked);
            tty.record_event("reconnect_processed");

            // Release the backpressured tty well before its 25 ms write timeout (`7 ms < 25 ms`):
            tty.release();
            for _ in 0..10 {
                tokio::task::yield_now().await;
            }
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }

            let snap_after_release = handle.latest_health();
            assert_eq!(
                snap_after_release.tx_commands_sent, 0,
                "stale in-flight HoldPosition must never complete after reconnect (prefix={prefix_allowance})"
            );
            assert_eq!(
                snap_after_release.tx_write_timeouts, 0,
                "stale cancellation must not be miscounted as a write timeout (prefix={prefix_allowance})"
            );
            assert_eq!(discard_calls.load(Ordering::Relaxed), 1);

            let events = tty.events();
            let purged_idx = events
                .iter()
                .position(|&e| e == "purged")
                .expect("expected TX purge event");
            assert!(
                !events.contains(&"tty_fifo_drained"),
                "partial pre-reconnect command bytes must be purged before tty drains (events={events:?})"
            );
            if let Some(first_wire_idx) = events.iter().position(|&e| e == "wire_write") {
                assert!(
                    purged_idx < first_wire_idx,
                    "TX purge must precede any post-reconnect wire write (events={events:?})"
                );
            }

            let post_release_wire = tty.take_wire_bytes();
            assert!(
                post_release_wire.starts_with(&COBS_ABORT_RESYNC),
                "post-purge wire must start with COBS_ABORT_RESYNC overflow padding + 0x00"
            );
            let (post_frames, post_errs) =
                decode_outbound_companion_frames(&post_release_wire[COBS_ABORT_RESYNC.len()..]);
            assert_eq!(
                post_errs, 0,
                "post-purge frames after COBS_ABORT_RESYNC must decode cleanly without partial-frame corruption"
            );
            assert!(
                !post_frames
                    .iter()
                    .any(|f| matches!(f, CompanionFrame::Command(_))),
                "zero CompanionFrame::Command frames may appear on wire before re-lock: {post_frames:?}"
            );
            let post_ping = post_frames
                .iter()
                .rev()
                .find_map(|f| match f {
                    CompanionFrame::Ping(p) => Some(*p),
                    _ => None,
                })
                .expect("expected post-reconnect Ping");

            // Reply with a valid Pong for the post-reconnect Ping -> re-locks and delivers HoldPosition:
            let relock_pong = McuFrame::Pong(PongFrame {
                ping_seq: post_ping.ping_seq,
                t1_companion_tx_us: post_ping.t1_companion_tx_us,
                t2_mcu_rx_us: 705_000,
                t3_mcu_tx_us: 705_050,
            });
            let relock_len = encode_mcu_frame(&relock_pong, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..relock_len]).await.unwrap();
            for _ in 0..10 {
                tokio::task::yield_now().await;
            }
            assert!(handle.latest_health().clock_locked);
            assert_eq!(handle.latest_health().tx_commands_sent, 1);
            tokio::time::advance(Duration::from_millis(20)).await;
            tokio::task::yield_now().await;
            assert_eq!(handle.latest_health().tx_write_timeouts, 0);

            let _ = handle.shutdown().await;
        }

        // 1b. Healthy mid-write RX refresh at `198 ms` extends stale deadline to `398.001 ms`
        //     so a Pending command released at `205 ms` completes normally without false purge.
        {
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let tty = BackpressuredTtyWriter::new();
            let discard_calls = Arc::new(AtomicU32::new(0));
            let discard_counter = Arc::clone(&discard_calls);

            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                tty.clone(),
                TrunkConfig {
                    write_timeout_us: 25_000,
                    ..TrunkConfig::default()
                },
                move || {
                    discard_counter.fetch_add(1, Ordering::Relaxed);
                    Ok(())
                },
            )
            .unwrap();

            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let init_hello = McuFrame::Hello(HelloFrame::current(0x1111_0002));
            let init_hello_len = encode_mcu_frame(&init_hello, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..init_hello_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let _ = tty.take_wire_bytes();
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let (init_frames, _) = decode_outbound_companion_frames(&tty.take_wire_bytes());
            let first_ping = init_frames
                .iter()
                .rev()
                .find_map(|f| match f {
                    CompanionFrame::Ping(p) => Some(*p),
                    _ => None,
                })
                .unwrap();

            tokio::time::advance(Duration::from_millis(1)).await;
            let pong = McuFrame::Pong(PongFrame {
                ping_seq: first_ping.ping_seq,
                t1_companion_tx_us: first_ping.t1_companion_tx_us,
                t2_mcu_rx_us: 500_000,
                t3_mcu_tx_us: 500_050,
            });
            let pong_len = encode_mcu_frame(&pong, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..pong_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }

            tokio::time::advance(Duration::from_millis(195)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            tty.clear_wire_and_events();
            tty.block_with_prefix(0);
            assert!(handle.set_command_mode(CompanionMode::HoldPosition));
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert!(tty.pending_polls() >= 1);

            // At `198 ms` (still healthy), McuTelemetry arrives and refreshes `last_rx_companion_us`:
            tokio::time::advance(Duration::from_millis(3)).await;
            let telem = McuFrame::Telemetry(sample_mcu_telemetry(
                699_000,
                ControlAuthority::McuFailsafe,
                0,
                0,
            ));
            let telem_len = encode_mcu_frame(&telem, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..telem_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }

            // Advance past original `200.001 ms` deadline to `205 ms` (`10 ms < 25 ms` write timeout):
            tokio::time::advance(Duration::from_millis(7)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert_eq!(discard_calls.load(Ordering::Relaxed), 0);

            tty.release();
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            let snap = handle.latest_health();
            assert_eq!(snap.tx_commands_sent, 1);
            assert_eq!(snap.tx_write_timeouts, 0);
            assert_eq!(discard_calls.load(Ordering::Relaxed), 0);
            let _ = handle.shutdown().await;
        }

        // 1c. Pending `Ping` at `200 ms` and Pending `Hello` at `1_000 ms` cancel on `StalePurge`
        //     (revoking aborted `Ping` correlation slot), and `on_tx_discard -> Err` fails closed
        //     across `Command`, `Ping`, and `Hello` `StalePurge` paths.
        {
            // Pending `Ping` cancelled at `200.001 ms` -> `abort_last_ping()` rejects late Pong:
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let tty = BackpressuredTtyWriter::new();
            let discard_calls = Arc::new(AtomicU32::new(0));
            let discard_counter = Arc::clone(&discard_calls);
            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                tty.clone(),
                TrunkConfig::default(),
                move || {
                    discard_counter.fetch_add(1, Ordering::Relaxed);
                    Ok(())
                },
            )
            .unwrap();

            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let hello = McuFrame::Hello(HelloFrame::current(0x1111_2222));
            let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..hello_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }

            // Advance through `175 ms` (`8` Pings at `0,25,50,75,100,125,150,175 ms`, seq `1..=8`):
            for _ in 0..7 {
                tokio::time::advance(Duration::from_millis(25)).await;
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
            }
            assert_eq!(handle.latest_health().tx_pings_sent, 8);

            // Stall right before the `200 ms` Ping (`ping_seq == 9`, `t1 == 200_000`, `200_000 - 0 <= 200_000`):
            tty.block_with_prefix(0);
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(tty.pending_polls() >= 1);
            assert_eq!(handle.latest_health().tx_pings_sent, 8);

            // Advance `2 ms` to `202 ms` -> `StalePurge` cancels Ping #9 and calls `abort_last_ping()`:
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert_eq!(discard_calls.load(Ordering::Relaxed), 1);
            assert_eq!(handle.latest_health().tx_pings_sent, 8);
            assert_eq!(handle.latest_health().tx_write_timeouts, 0);

            tty.release();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            // A late/spoofed Pong referencing aborted Ping #9 (`t1 == 200_000`) must be rejected:
            let spoof_pong = McuFrame::Pong(PongFrame {
                ping_seq: 9,
                t1_companion_tx_us: 200_000,
                t2_mcu_rx_us: 201_000,
                t3_mcu_tx_us: 201_050,
            });
            let spoof_len = encode_mcu_frame(&spoof_pong, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..spoof_len]).await.unwrap();
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let snap = handle.latest_health();
            assert_eq!(snap.unmatched_pongs, 1);
            assert!(!snap.clock_locked);
            assert!(
                snap.tx_pings_sent >= 9,
                "writer_task must keep running and emit subsequent Pings after successful Ping StalePurge"
            );
            let _ = handle.shutdown().await;
        }

        // Pending `Hello` at `1_000 ms` (`last_rx == 800 ms`) cancels on `StalePurge`, and
        // `on_tx_discard -> Err` fails closed on `Command`, `Ping`, and `Hello` `StalePurge`:
        for fail_discard in [false, true] {
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let tty = BackpressuredTtyWriter::new();
            let should_fail = Arc::new(AtomicBool::new(false));
            let fail_flag = Arc::clone(&should_fail);
            let discard_calls = Arc::new(AtomicU32::new(0));
            let discard_counter = Arc::clone(&discard_calls);

            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                tty.clone(),
                TrunkConfig::default(),
                move || {
                    discard_counter.fetch_add(1, Ordering::Relaxed);
                    if fail_flag.load(Ordering::Relaxed) {
                        Err(std::io::Error::other(
                            "simulated discard error on Hello StalePurge",
                        ))
                    } else {
                        Ok(())
                    }
                },
            )
            .unwrap();

            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            for step in 0..=8 {
                if step > 0 {
                    tokio::time::advance(Duration::from_millis(100)).await;
                }
                let telem = McuFrame::Telemetry(sample_mcu_telemetry(
                    step * 100_000,
                    ControlAuthority::McuFailsafe,
                    0,
                    0,
                ));
                let len = encode_mcu_frame(&telem, &mut wire_buf).unwrap().len();
                mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
            }
            // Now at `t = 800 ms` (`last_rx == 800_000 us`, `tx_hellos_sent == 1` from `t = 0`).
            // Advance to `975 ms`, then allow 1 write (`1_000 ms` Ping) and block on the 2nd write (`1_000 ms` Hello):
            for _ in 0..7 {
                tokio::time::advance(Duration::from_millis(25)).await;
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
            }
            assert_eq!(handle.latest_health().tx_hellos_sent, 1);
            should_fail.store(fail_discard, Ordering::Relaxed);
            tty.block_after_writes(1);
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(tty.pending_polls() >= 1);
            assert_eq!(handle.latest_health().tx_hellos_sent, 1);

            // Advance `2 ms` to `1_002 ms` (`1_002_000 - 800_000 > 200_000`) -> `Hello` hits `StalePurge`:
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            let snap = handle.latest_health();
            assert_eq!(discard_calls.load(Ordering::Relaxed), 1);
            assert_eq!(snap.tx_hellos_sent, 1);
            assert_eq!(snap.tx_write_timeouts, 0);
            assert_eq!(snap.transport_closed, fail_discard);
            tty.release();
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            if !fail_discard {
                assert_eq!(
                    handle.latest_health().tx_hellos_sent,
                    2,
                    "writer_task must keep running and re-send overdue Hello after successful Hello StalePurge"
                );
            }
            let _ = handle.shutdown().await;
        }

        // `on_tx_discard -> Err` on `Command` `StalePurge` and `Ping` `StalePurge` also fail closed:
        {
            // Command `StalePurge` discard error:
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let tty = BackpressuredTtyWriter::new();
            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                tty.clone(),
                TrunkConfig::default(),
                || Err(std::io::Error::other("discard error on Command StalePurge")),
            )
            .unwrap();
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let init_hello = McuFrame::Hello(HelloFrame::current(0xCAFE_2020));
            let init_hello_len = encode_mcu_frame(&init_hello, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..init_hello_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let _ = tty.take_wire_bytes();
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let (init_frames, _) = decode_outbound_companion_frames(&tty.take_wire_bytes());
            let first_ping = init_frames
                .iter()
                .rev()
                .find_map(|f| match f {
                    CompanionFrame::Ping(p) => Some(*p),
                    _ => None,
                })
                .unwrap();
            tokio::time::advance(Duration::from_millis(1)).await;
            let pong = McuFrame::Pong(PongFrame {
                ping_seq: first_ping.ping_seq,
                t1_companion_tx_us: first_ping.t1_companion_tx_us,
                t2_mcu_rx_us: 500_000,
                t3_mcu_tx_us: 500_050,
            });
            let pong_len = encode_mcu_frame(&pong, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..pong_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(handle.latest_health().clock_locked);
            tokio::time::advance(Duration::from_millis(195)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            tty.block_with_prefix(0);
            assert!(handle.set_command_mode(CompanionMode::HoldPosition));
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(tty.pending_polls() >= 1);
            let out = drive_trunk_until_exit(handle, Some(50)).await;
            assert!(!out.healthy);
            assert!(out.snapshot.transport_closed);
            assert_eq!(out.snapshot.tx_commands_sent, 0);

            // Ping `StalePurge` discard error:
            let (mut mcu_tx_p, comp_rx_p) = tokio::io::duplex(4096);
            let tty_p = BackpressuredTtyWriter::new();
            let handle_p = spawn_companion_trunk_io_with_tx_discard(
                comp_rx_p,
                tty_p.clone(),
                TrunkConfig::default(),
                || Err(std::io::Error::other("discard error on Ping StalePurge")),
            )
            .unwrap();
            let hello = McuFrame::Hello(HelloFrame::current(0x3333_4444));
            let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();
            mcu_tx_p.write_all(&wire_buf[..hello_len]).await.unwrap();
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            for _ in 0..7 {
                tokio::time::advance(Duration::from_millis(25)).await;
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
            }
            tty_p.block_with_prefix(0);
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(tty_p.pending_polls() >= 1);
            let out_p = drive_trunk_until_exit(handle_p, Some(50)).await;
            assert!(!out_p.healthy);
            assert!(out_p.snapshot.transport_closed);
        }

        // 1d. Pending write started while `next_stale_deadline_us() == None` arms the stale timer
        //     as soon as accepted RX transitions `None -> Some`, both at startup (before the first
        //     RX frame ever arrives) and when a fresh RX frame arrives after a prior stale interval:
        {
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let tty = BackpressuredTtyWriter::new();
            tty.block_with_prefix(1);
            let discard_tty = tty.clone();
            let discard_calls = Arc::new(AtomicU32::new(0));
            let discard_counter = Arc::clone(&discard_calls);

            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                tty.clone(),
                TrunkConfig {
                    write_timeout_us: 1_000_000,
                    ..TrunkConfig::default()
                },
                move || {
                    discard_tty.discard_kernel_tx();
                    discard_counter.fetch_add(1, Ordering::Relaxed);
                    Ok(())
                },
            )
            .unwrap();

            // Startup Ping #1 queues 1 byte into `kernel_tx_fifo` and parks in `Poll::Pending`
            // while `next_stale_deadline_us() == None`:
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert!(tty.pending_polls() >= 1);
            assert_eq!(tty.queued_fifo_len(), 1);
            assert_eq!(discard_calls.load(Ordering::Relaxed), 0);

            // At `t = 1 ms`, send the first valid RX `Hello` (`None -> Some(201_001 us)`), then
            // keep RX open & silent and leave TX blocked:
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            tokio::time::advance(Duration::from_millis(1)).await;
            let hello = McuFrame::Hello(HelloFrame::current(0x7788_99AA));
            let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..hello_len]).await.unwrap();
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert_eq!(handle.latest_health().rx_hello_frames, 1);

            // At `t = 200 ms` (`199 ms <= 200 ms` since Hello), byte is still queued with 0 discards:
            tokio::time::advance(Duration::from_millis(199)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert_eq!(tty.queued_fifo_len(), 1);
            assert_eq!(discard_calls.load(Ordering::Relaxed), 0);
            assert_eq!(handle.latest_health().tx_write_timeouts, 0);

            // Advance `2 ms` to `t = 202 ms` (just past `201.001 ms` stale deadline, well before
            // `1 s` write timeout) with TX still held `Pending`:
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            let snap_startup_purge = handle.latest_health();
            assert_eq!(discard_calls.load(Ordering::Relaxed), 1);
            assert_eq!(tty.queued_fifo_len(), 0);
            assert_eq!(snap_startup_purge.tx_write_timeouts, 0);
            assert_eq!(snap_startup_purge.tx_pings_sent, 0);

            let _ = handle.shutdown().await;
        }

        // 1e. Pending write started during a prior `Stale` interval (`stale_invalidated == true`,
        //     `next_stale_deadline_us() == None`) ALSO arms the stale timer when the next valid RX
        //     frame arrives (`None -> Some`), purging queued bytes just past the new stale deadline:
        {
            let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
            let tty = BackpressuredTtyWriter::new();
            let discard_tty = tty.clone();
            let discard_calls = Arc::new(AtomicU32::new(0));
            let discard_counter = Arc::clone(&discard_calls);

            let handle = spawn_companion_trunk_io_with_tx_discard(
                comp_rx,
                tty.clone(),
                TrunkConfig {
                    write_timeout_us: 1_000_000,
                    ..TrunkConfig::default()
                },
                move || {
                    discard_tty.discard_kernel_tx();
                    discard_counter.fetch_add(1, Ordering::Relaxed);
                    Ok(())
                },
            )
            .unwrap();

            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let hello = McuFrame::Hello(HelloFrame::current(0xA1B2_C3D4));
            let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..hello_len]).await.unwrap();
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert_eq!(handle.latest_health().rx_hello_frames, 1);

            // Advance `205 ms` (`8` Pings + `Stale` transition at `200.001 ms`) so the session is
            // already in a prior stale interval (`stale_invalidated == true`, `next_stale_deadline_us() == None`):
            for _ in 0..8 {
                tokio::time::advance(Duration::from_millis(25)).await;
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
            }
            tokio::time::advance(Duration::from_millis(5)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            // Wait for the `225 ms` Ping to consume the initial stale purge cleanly:
            tokio::time::advance(Duration::from_millis(20)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert_eq!(handle.latest_health().state, LinkHealthState::Stale);
            let baseline_discards = discard_calls.load(Ordering::Relaxed);
            assert_eq!(baseline_discards, 1);
            assert_eq!(tty.queued_fifo_len(), 0);

            // Now block TX with a 1-byte prefix and advance `25 ms` to `t = 250 ms` so Ping starts
            // `Pending` while `stale_invalidated == true` (`next_stale_deadline_us() == None`):
            tty.block_with_prefix(1);
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert!(tty.pending_polls() >= 1);
            assert_eq!(tty.queued_fifo_len(), 1);
            assert_eq!(discard_calls.load(Ordering::Relaxed), baseline_discards);

            // At `t = 251 ms`, send a valid `Hello` following the prior stale interval (`None -> Some`),
            // then keep RX silent and TX held `Pending`:
            tokio::time::advance(Duration::from_millis(1)).await;
            mcu_tx.write_all(&wire_buf[..hello_len]).await.unwrap();
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            assert_eq!(handle.latest_health().rx_hello_frames, 2);

            // At `t = 450 ms` (`199 ms <= 200 ms` since Hello), byte is still queued with 0 new discards:
            tokio::time::advance(Duration::from_millis(199)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert_eq!(tty.queued_fifo_len(), 1);
            assert_eq!(discard_calls.load(Ordering::Relaxed), baseline_discards);
            assert_eq!(handle.latest_health().tx_write_timeouts, 0);

            // Advance `2 ms` to `t = 452 ms` (just past `451.001 ms` stale deadline, far below `1 s`
            // write timeout) with TX still held `Pending`:
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
            let snap_post_stale = handle.latest_health();
            assert_eq!(discard_calls.load(Ordering::Relaxed), baseline_discards + 1);
            assert_eq!(tty.queued_fifo_len(), 0);
            assert_eq!(snap_post_stale.tx_write_timeouts, 0);

            let _ = handle.shutdown().await;
        }
    }

    // spec: wire-link / Companion trunk exclusive port lock, Stale TX buffer purge, and opt-in Gate-3 bench producer
    #[tokio::test(start_paused = true)]
    async fn stale_purge_deadline_epoch_and_guarded_writer_unit_boundaries() {
        use std::task::Waker;

        // 1. Direct `next_stale_deadline_us`, `stale_purge_epoch`, and `has_pending_stale_tx_purge`:
        let mut core = CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        assert_eq!(core.next_stale_deadline_us(), None);
        assert_eq!(core.stale_purge_epoch(), 0);
        assert!(!core.has_pending_stale_tx_purge());

        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let hello = McuFrame::Hello(HelloFrame::current(0x55AA_0001));
        let hello_len = encode_mcu_frame(&hello, &mut wire_buf).unwrap().len();
        core.ingest_rx_bytes(1_000, &wire_buf[..hello_len]);
        assert_eq!(core.next_stale_deadline_us(), Some(201_001));
        assert_eq!(core.stale_purge_epoch(), 1);

        // Steady-state RX while `next_stale_deadline_us().is_some()` does NOT bump `stale_purge_epoch`:
        core.ingest_rx_bytes(2_000, &wire_buf[..hello_len]);
        assert_eq!(core.next_stale_deadline_us(), Some(202_001));
        assert_eq!(core.stale_purge_epoch(), 1);

        // Exact boundary `202_000 us` (`200_000 us` elapsed) is NOT stale yet:
        core.expire_if_stale(202_000);
        assert!(!core.has_pending_stale_tx_purge());
        assert_eq!(core.stale_purge_epoch(), 1);
        assert_eq!(core.next_stale_deadline_us(), Some(202_001));

        // `202_001 us` (`200_001 us` elapsed) enters Stale once and increments epoch to 2:
        core.expire_if_stale(202_001);
        assert!(core.has_pending_stale_tx_purge());
        assert_eq!(core.stale_purge_epoch(), 2);
        assert_eq!(core.next_stale_deadline_us(), None);

        // Repeated `expire_if_stale` while already stale does not bump epoch again:
        core.expire_if_stale(250_000);
        assert_eq!(core.stale_purge_epoch(), 2);
        assert!(core.take_pending_stale_tx_purge());
        assert!(!core.has_pending_stale_tx_purge());

        // Reconnect RX (`None -> Some`) increments epoch to 3, and second stale transition to 4:
        core.ingest_rx_bytes(300_000, &wire_buf[..hello_len]);
        assert_eq!(core.next_stale_deadline_us(), Some(500_001));
        assert_eq!(core.stale_purge_epoch(), 3);
        core.expire_if_stale(500_001);
        assert_eq!(core.stale_purge_epoch(), 4);
        assert!(core.has_pending_stale_tx_purge());

        // `note_stream_closed` clears pending purge and suppresses `next_stale_deadline_us` + epoch bumps:
        let mut closed_core =
            CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        closed_core.ingest_rx_bytes(1_000, &wire_buf[..hello_len]);
        assert_eq!(closed_core.next_stale_deadline_us(), Some(201_001));
        assert_eq!(closed_core.stale_purge_epoch(), 1);
        closed_core.note_stream_closed();
        assert_eq!(closed_core.next_stale_deadline_us(), None);
        assert!(!closed_core.has_pending_stale_tx_purge());
        closed_core.ingest_rx_bytes(2_000, &wire_buf[..hello_len]);
        assert_eq!(closed_core.stale_purge_epoch(), 1);
        closed_core.expire_if_stale(500_000);
        assert!(!closed_core.has_pending_stale_tx_purge());

        // 2. `PurgeGuardedWriter` delegates `flush`/`shutdown` and aborts `poll_write` in the
        //    sub-millisecond window (`200_500 us` < Tokio's `201 ms` timer wheel slot) if the
        //    tty waker fires before `sleep_until` ticks:
        #[derive(Default)]
        struct SubMsWriterState {
            blocked: bool,
            flushed: bool,
            shut_down: bool,
            bytes_written: usize,
            waker: Option<Waker>,
        }

        #[derive(Clone, Default)]
        struct SubMsWriter(Arc<Mutex<SubMsWriterState>>);

        impl AsyncWrite for SubMsWriter {
            fn poll_write(
                self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                let mut g = self.0.lock().unwrap();
                if g.blocked {
                    g.waker = Some(cx.waker().clone());
                    Poll::Pending
                } else {
                    g.bytes_written += buf.len();
                    Poll::Ready(Ok(buf.len()))
                }
            }

            fn poll_flush(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                self.0.lock().unwrap().flushed = true;
                Poll::Ready(Ok(()))
            }

            fn poll_shutdown(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                self.0.lock().unwrap().shut_down = true;
                Poll::Ready(Ok(()))
            }
        }

        let boot = Instant::now();
        let shared_core = Arc::new(Mutex::new(CompanionTrunkCore::new(
            200_000,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        )));
        shared_core
            .lock()
            .unwrap()
            .ingest_rx_bytes(0, &wire_buf[..hello_len]);

        let mut raw_writer = SubMsWriter::default();
        {
            let mut guarded = PurgeGuardedWriter {
                inner: &mut raw_writer,
                boot,
                core: &shared_core,
                expected_boot_epoch: None,
                arm_guard: None,
                cmd_deadline_us: None,
                staged_mode_guard: None,
                aborted_for_stale_purge: false,
                aborted_for_boot_epoch: false,
                aborted_for_arm_guard: false,
                aborted_for_cmd_expired: false,
                aborted_for_mode_superseded: false,
                wrote_any_bytes: false,
            };
            guarded.flush().await.unwrap();
            guarded.shutdown().await.unwrap();
        }
        assert!(raw_writer.0.lock().unwrap().flushed);
        assert!(raw_writer.0.lock().unwrap().shut_down);

        // Block `raw_writer` at `t = 200_000 us` (`<= 200_000`, healthy; `sleep_until(200_001 us)`
        // rounds up to `201 ms` on Tokio's timer wheel), then advance `500 us` (`200_500 us`) and
        // wake `raw_writer`'s `Waker` directly -> `PurgeGuardedWriter::poll_write` aborts immediately!
        tokio::time::advance(Duration::from_millis(200)).await;
        raw_writer.0.lock().unwrap().blocked = true;
        let (_purge_tx, purge_rx) = watch::channel(0u64);
        let (_stop_tx, stop_rx) = watch::channel(false);
        let core_for_task = Arc::clone(&shared_core);
        let mut task_writer = raw_writer.clone();
        let mut task_purge_rx = purge_rx;
        let mut task_stop_rx = stop_rx;
        let write_handle = tokio::spawn(async move {
            let mut need_resync = false;
            write_frame_bounded(
                &mut task_writer,
                &[0x01, 0x02, 0x00],
                Duration::from_millis(50),
                boot,
                &core_for_task,
                &mut task_purge_rx,
                &mut task_stop_rx,
                &mut need_resync,
                None,
            )
            .await
        });
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        assert!(!write_handle.is_finished());

        tokio::time::advance(Duration::from_micros(500)).await;
        let waker = {
            let mut g = raw_writer.0.lock().unwrap();
            g.blocked = false;
            g.waker.take().expect("expected pending writer waker")
        };
        waker.wake();
        let sub_ms_outcome = write_handle.await.unwrap();
        assert_eq!(sub_ms_outcome, WriteOutcome::StalePurge);
        assert_eq!(raw_writer.0.lock().unwrap().bytes_written, 0);

        // 3. `purge_rx.changed()` ignores spurious wakeups when `!has_pending_stale_tx_purge()` and
        //    cancels immediately when `has_pending_stale_tx_purge()` becomes true (even when
        //    `next_stale_deadline_us() == None`):
        let fresh_core = Arc::new(Mutex::new(CompanionTrunkCore::new(
            200_000,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        )));
        let (purge_tx2, mut purge_rx2) = watch::channel(0u64);
        let (_stop_tx2, mut stop_rx2) = watch::channel(false);
        let blocked_writer = SubMsWriter::default();
        blocked_writer.0.lock().unwrap().blocked = true;
        let mut task_writer2 = blocked_writer.clone();
        let core_for_task2 = Arc::clone(&fresh_core);
        let write_handle2 = tokio::spawn(async move {
            let mut need_resync = false;
            write_frame_bounded(
                &mut task_writer2,
                &[0x01, 0x02, 0x00],
                Duration::from_millis(50),
                boot,
                &core_for_task2,
                &mut purge_rx2,
                &mut stop_rx2,
                &mut need_resync,
                None,
            )
            .await
        });
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        // Spurious `purge_tx2.send(1)` without `pending_stale_tx_purge` does NOT cancel:
        purge_tx2.send(1).unwrap();
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        assert!(!write_handle2.is_finished());

        // Setting `pending_stale_tx_purge = true` and notifying `purge_tx2.send(2)` cancels immediately:
        fresh_core.lock().unwrap().pending_stale_tx_purge = true;
        purge_tx2.send(2).unwrap();
        let purge_rx_outcome = write_handle2.await.unwrap();
        assert_eq!(purge_rx_outcome, WriteOutcome::StalePurge);
    }

    // spec: wire-link / Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn purge_guarded_writer_samples_time_after_core_lock_contention_for_arm_and_command() {
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::task::{Context, Poll};

        #[derive(Clone, Default)]
        struct CountingWriter(Arc<Mutex<usize>>);
        impl AsyncWrite for CountingWriter {
            fn poll_write(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                *self.0.lock().unwrap() += buf.len();
                Poll::Ready(Ok(buf.len()))
            }
            fn poll_flush(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
            fn poll_shutdown(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
        }

        let boot = Instant::now();
        let mut core = CompanionTrunkCore::new(500_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let hello_len =
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(0x1111)), &mut wire_buf)
                .unwrap()
                .len();
        let t0 = elapsed_us(boot);
        core.ingest_rx_bytes(t0, &wire_buf[..hello_len]);
        // Lock clock via Ping/Pong sample so ArmRequestIntent succeeds.
        let t1 = elapsed_us(boot);
        let ping_seq = core.next_ping_seq;
        let _ = core.encode_ping(t1, &mut wire_buf).unwrap();
        let pong = McuFrame::Pong(PongFrame {
            ping_seq,
            t1_companion_tx_us: t1,
            t2_mcu_rx_us: 100_000 + t1,
            t3_mcu_tx_us: 100_000 + t1,
        });
        let plen = encode_mcu_frame(&pong, &mut wire_buf).unwrap().len();
        let t4 = elapsed_us(boot);
        core.ingest_rx_bytes(t4, &wire_buf[..plen]);
        assert!(core.snapshot(t4).clock_locked);

        // 1. Hold `core` lock across a 15 ms deadline while `PurgeGuardedWriter::poll_write`
        //    contends on `core.lock()` for an ArmRequest -> must abort with ArmGuardInvalidated!
        let now_arm = elapsed_us(boot);
        let arm_exp = now_arm + 15_000;
        let arm_intent = core.begin_arm_request_before(now_arm, arm_exp).unwrap();
        let arm_guard = arm_intent.write_guard();
        let shared_core = Arc::new(Mutex::new(core));
        let entered = Arc::new(AtomicBool::new(false));
        let entered_clone = Arc::clone(&entered);
        let core_holder = Arc::clone(&shared_core);
        let holder = std::thread::spawn(move || {
            let _guard = core_holder.lock().unwrap();
            entered_clone.store(true, Ordering::Release);
            std::thread::sleep(Duration::from_millis(35));
        });
        while !entered.load(Ordering::Acquire) {
            std::thread::yield_now();
        }
        let mut writer = CountingWriter::default();
        let (_ptx, mut prx) = watch::channel(0u64);
        let (_stx, mut srx) = watch::channel(false);
        let mut need_resync = false;
        let arm_outcome = write_frame_bounded_inner(
            &mut writer,
            &[0x01, 0x02, 0x00],
            Duration::from_millis(100),
            boot,
            &shared_core,
            &mut prx,
            &mut srx,
            &mut need_resync,
            Some(arm_guard.boot_session_epoch),
            Some(arm_guard),
            None,
            None,
        )
        .await;
        holder.join().unwrap();
        assert_eq!(arm_outcome, WriteOutcome::ArmGuardInvalidated);
        assert_eq!(*writer.0.lock().unwrap(), 0);

        // 2. Hold `core` lock across a 15 ms deadline for a deadline-bounded StagedCommand ->
        //    must abort with CommandExpired and emit zero bytes!
        let cmd_exp = elapsed_us(boot) + 15_000;
        let entered2 = Arc::new(AtomicBool::new(false));
        let entered2_clone = Arc::clone(&entered2);
        let core_holder2 = Arc::clone(&shared_core);
        let holder2 = std::thread::spawn(move || {
            let _guard = core_holder2.lock().unwrap();
            entered2_clone.store(true, Ordering::Release);
            std::thread::sleep(Duration::from_millis(35));
        });
        while !entered2.load(Ordering::Acquire) {
            std::thread::yield_now();
        }
        let mut writer2 = CountingWriter::default();
        let mut need_resync2 = false;
        let cmd_outcome = write_frame_bounded_inner(
            &mut writer2,
            &[0x01, 0x02, 0x00],
            Duration::from_millis(100),
            boot,
            &shared_core,
            &mut prx,
            &mut srx,
            &mut need_resync2,
            None,
            None,
            Some(cmd_exp),
            None,
        )
        .await;
        holder2.join().unwrap();
        assert_eq!(cmd_outcome, WriteOutcome::CommandExpired);
        assert_eq!(*writer2.0.lock().unwrap(), 0);
    }

    // spec: wire-link / Companion trunk opens Linux and macOS pseudo-terminals
    #[test]
    fn macos_pty_speed_retry_is_limited_to_enotty_on_pty_slave_paths() {
        let enotty =
            || tokio_serial::Error::new(tokio_serial::ErrorKind::Unknown, "Not a typewriter");
        assert!(is_macos_pty_speed_failure("/dev/ttys005", &enotty()));
        for path in [
            "/dev/ttys",
            "/dev/ttysa1",
            "/dev/ttys005x",
            "/dev/tty.usbserial-A1",
            "/dev/cu.usbserial-A1",
            "/dev/ttyAMA3",
        ] {
            assert!(
                !is_macos_pty_speed_failure(path, &enotty()),
                "{path} must not retry"
            );
        }
        let lock = tokio_serial::Error::new(
            tokio_serial::ErrorKind::NoDevice,
            "Unable to acquire exclusive lock on serial port",
        );
        let other_unknown =
            tokio_serial::Error::new(tokio_serial::ErrorKind::Unknown, "Input/output error");
        assert!(!is_macos_pty_speed_failure("/dev/ttys005", &lock));
        assert!(!is_macos_pty_speed_failure("/dev/ttys005", &other_unknown));
    }

    // spec: wire-link / Companion trunk opens Linux and macOS pseudo-terminals
    #[cfg(unix)]
    #[tokio::test]
    async fn open_serial_trunk_opens_a_held_pty_by_path_and_keeps_the_lock() {
        // Both ends stay open, as `bbsim mcu --pty` holds them.
        let (mut master, slave) = SerialStream::pair().unwrap();
        let path = SerialPort::name(&slave).expect("pty slave path");
        let cfg = TrunkConfig {
            serial_port: path.clone(),
            ..TrunkConfig::default()
        };
        assert_eq!(cfg.baud_rate, 921_600);

        // On macOS the plain open must fail with the text the retry matches; if a `serialport`
        // upgrade changes it, this fails before the retry silently stops firing.
        #[cfg(target_os = "macos")]
        {
            let raw = SerialStream::open(&build_serial_port_builder(&cfg).unwrap()).unwrap_err();
            assert!(
                is_macos_pty_speed_failure(&path, &raw),
                "unexpected raw error: {raw:?}"
            );
        }

        let mut port = open_serial_trunk(&cfg).expect("pty must open by path");
        assert!(port.exclusive());

        let second = open_serial_trunk(&cfg);
        assert!(matches!(
            second,
            Err(TrunkError::SerialOpen(ref e)) if e.kind() == tokio_serial::ErrorKind::NoDevice
        ));

        port.write_all(&[0x11, 0x22, 0x00]).await.unwrap();
        let mut got = [0u8; 3];
        tokio::time::timeout(Duration::from_secs(2), master.read_exact(&mut got))
            .await
            .expect("bytes must reach the master")
            .unwrap();
        assert_eq!(got, [0x11, 0x22, 0x00]);
        drop(slave);
    }

    /// A symlink this test created; dropping it removes only that link, never anything it found.
    #[cfg(unix)]
    struct SymlinkFixture(std::path::PathBuf);

    #[cfg(unix)]
    impl Drop for SymlinkFixture {
        fn drop(&mut self) {
            let _ = std::fs::remove_file(&self.0);
        }
    }

    /// Creates a symlink to `target` at the first free `<dir>/<stem>-<pid>-<n>`; an existing
    /// entry at a candidate path is left untouched and the next candidate is tried.
    #[cfg(unix)]
    fn create_unique_symlink(dir: &std::path::Path, stem: &str, target: &str) -> SymlinkFixture {
        for n in 0..1_000u32 {
            let candidate = dir.join(format!("{stem}-{}-{n}", std::process::id()));
            match std::os::unix::fs::symlink(target, &candidate) {
                Ok(()) => return SymlinkFixture(candidate),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(e) => panic!("symlink {}: {e}", candidate.display()),
            }
        }
        panic!("no free fixture path for {stem} in {}", dir.display());
    }

    // spec: wire-link / Companion trunk opens Linux and macOS pseudo-terminals
    #[cfg(unix)]
    #[test]
    fn symlink_fixture_skips_an_existing_path_and_removes_only_its_own_link() {
        let dir = std::env::temp_dir();
        let stem = format!(
            "bbnav-fixture-collision-{}",
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        );
        // Occupy the first candidate path with a file this test owns.
        let occupied = dir.join(format!("{stem}-{}-0", std::process::id()));
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&occupied)
            .and_then(|mut f| std::io::Write::write_all(&mut f, b"keep"))
            .unwrap();

        let fixture = create_unique_symlink(&dir, &stem, "/dev/null");
        let link = fixture.0.clone();
        assert_ne!(link, occupied);
        assert!(
            std::fs::symlink_metadata(&link)
                .unwrap()
                .file_type()
                .is_symlink()
        );
        assert_eq!(std::fs::read(&occupied).unwrap(), b"keep");

        drop(fixture);
        assert!(
            std::fs::symlink_metadata(&link).is_err(),
            "fixture link must be removed"
        );
        assert_eq!(
            std::fs::read(&occupied).unwrap(),
            b"keep",
            "existing entry must survive"
        );
        std::fs::remove_file(&occupied).unwrap();
    }

    // spec: wire-link / Companion trunk opens Linux and macOS pseudo-terminals
    #[cfg(target_os = "macos")]
    #[tokio::test]
    async fn open_serial_trunk_does_not_retry_a_pty_reached_through_another_path() {
        // A symlink to a pty fails the same way but is outside the pty-slave namespace, so the
        // retry must not fire: only `/dev/ttys<digits>` opens without a line speed.
        let (_master, slave) = SerialStream::pair().unwrap();
        let target = SerialPort::name(&slave).expect("pty slave path");
        let link = create_unique_symlink(&std::env::temp_dir(), "bbnav-pty-link", &target);
        let link_path = link.0.to_string_lossy().into_owned();
        assert!(!is_macos_pty_speed_failure(
            &link_path,
            &tokio_serial::Error::new(tokio_serial::ErrorKind::Unknown, "Not a typewriter")
        ));
        let opened = open_serial_trunk(&TrunkConfig {
            serial_port: link_path,
            ..TrunkConfig::default()
        });
        // The ENOTTY from the speed ioctl comes back unretried.
        assert!(matches!(
            opened,
            Err(TrunkError::SerialOpen(ref e)) if e.description == "Not a typewriter"
        ));
    }

    // spec: mavlink-edge / Trunk MAVLink CLI validation and pre-EKF DirectBench inputs
    #[test]
    fn trunk_mavlink_cli_validation_matrix() {
        let argv = |list: &[&str]| list.iter().map(|s| (*s).to_string()).collect::<Vec<_>>();

        // Valid loopback bind + loopback peer + sysid 254; tap_capacity stays None (no tap needed solely for DirectBench).
        let lb = parse_trunk_args(&argv(&[
            "--mavlink-udp",
            "127.0.0.1:14550",
            "--mavlink-peer",
            "127.0.0.1:14551",
            "--sysid",
            "254",
        ]))
        .expect("loopback with loopback peer must parse");
        assert_eq!(lb.mavlink_udp.as_deref(), Some("127.0.0.1:14550"));
        assert!(!lb.mavlink_allow_network_bind);
        assert_eq!(lb.mavlink_peer, Some("127.0.0.1:14551".parse().unwrap()));
        assert_eq!(lb.sysid, 254);
        assert_eq!(lb.tap_capacity, None);

        // Valid IPv6 loopback bind + IPv6 loopback peer.
        let lb6 = parse_trunk_args(&argv(&[
            "--mavlink-udp",
            "[::1]:14550",
            "--mavlink-peer",
            "[::1]:14551",
        ]))
        .expect("IPv6 loopback pair must parse");
        assert_eq!(lb6.mavlink_peer, Some("[::1]:14551".parse().unwrap()));

        // Valid network bind with explicit override + LAN peer (IPv4 and IPv6).
        let lan = parse_trunk_args(&argv(&[
            "--mavlink-udp",
            "0.0.0.0:14550",
            "--mavlink-allow-network-bind",
            "--mavlink-peer",
            "192.168.1.50:14550",
        ]))
        .expect("allowed LAN bind with unicast peer must parse");
        assert!(lan.mavlink_allow_network_bind);
        assert_eq!(lan.tap_capacity, None);

        let lan6 = parse_trunk_args(&argv(&[
            "--mavlink-udp",
            "[::]:14550",
            "--mavlink-allow-network-bind",
            "--mavlink-peer",
            "[fe80::1]:14550",
        ]))
        .expect("allowed IPv6 LAN bind with unicast peer must parse");
        assert_eq!(lan6.mavlink_peer, Some("[fe80::1]:14550".parse().unwrap()));

        // Valid IPv4-mapped unicast peer on dual-stack IPv6 network bind.
        let lan6_mapped = parse_trunk_args(&argv(&[
            "--mavlink-udp",
            "[::]:14550",
            "--mavlink-allow-network-bind",
            "--mavlink-peer",
            "[::ffff:192.168.1.50]:14550",
        ]))
        .expect("allowed IPv6 LAN bind with IPv4-mapped unicast peer must parse");
        assert_eq!(
            lan6_mapped.mavlink_peer,
            Some("[::ffff:192.168.1.50]:14550".parse().unwrap())
        );

        // sysid 255 remains valid when --mavlink-udp is NOT set.
        assert!(parse_trunk_args(&argv(&["--sysid", "255"])).is_ok());

        // Rejected invalid combinations.
        let rejected: &[(&str, &[&str])] = &[
            (
                "network bind without override",
                &["--mavlink-udp", "0.0.0.0:14550"],
            ),
            ("hostname bind", &["--mavlink-udp", "localhost:14550"]),
            ("orphan network override", &["--mavlink-allow-network-bind"]),
            ("orphan peer", &["--mavlink-peer", "127.0.0.1:14551"]),
            ("missing --mavlink-udp value", &["--mavlink-udp"]),
            (
                "missing --mavlink-peer value",
                &["--mavlink-udp", "127.0.0.1:14550", "--mavlink-peer"],
            ),
            (
                "hostname peer",
                &[
                    "--mavlink-udp",
                    "127.0.0.1:14550",
                    "--mavlink-peer",
                    "localhost:14551",
                ],
            ),
            (
                "peer port 0",
                &[
                    "--mavlink-udp",
                    "127.0.0.1:14550",
                    "--mavlink-peer",
                    "127.0.0.1:0",
                ],
            ),
            (
                "peer unspecified v4",
                &[
                    "--mavlink-udp",
                    "0.0.0.0:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "0.0.0.0:14550",
                ],
            ),
            (
                "peer unspecified v6",
                &[
                    "--mavlink-udp",
                    "[::]:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "[::]:14550",
                ],
            ),
            (
                "peer multicast v4",
                &[
                    "--mavlink-udp",
                    "0.0.0.0:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "224.0.0.1:14550",
                ],
            ),
            (
                "peer multicast v6",
                &[
                    "--mavlink-udp",
                    "[::]:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "[ff02::1]:14550",
                ],
            ),
            (
                "peer broadcast v4",
                &[
                    "--mavlink-udp",
                    "0.0.0.0:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "255.255.255.255:14550",
                ],
            ),
            (
                "peer v4-mapped multicast on v6 bind",
                &[
                    "--mavlink-udp",
                    "[::]:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "[::ffff:224.0.0.1]:14550",
                ],
            ),
            (
                "peer v4-mapped unspecified on v6 bind",
                &[
                    "--mavlink-udp",
                    "[::]:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "[::ffff:0.0.0.0]:14550",
                ],
            ),
            (
                "peer v4-mapped broadcast on v6 bind",
                &[
                    "--mavlink-udp",
                    "[::]:14550",
                    "--mavlink-allow-network-bind",
                    "--mavlink-peer",
                    "[::ffff:255.255.255.255]:14550",
                ],
            ),
            (
                "family mismatch v4 bind v6 peer",
                &[
                    "--mavlink-udp",
                    "127.0.0.1:14550",
                    "--mavlink-peer",
                    "[::1]:14551",
                ],
            ),
            (
                "family mismatch v6 bind v4 peer",
                &[
                    "--mavlink-udp",
                    "[::1]:14550",
                    "--mavlink-peer",
                    "127.0.0.1:14551",
                ],
            ),
            (
                "non-loopback peer on loopback v4 bind",
                &[
                    "--mavlink-udp",
                    "127.0.0.1:14550",
                    "--mavlink-peer",
                    "192.168.1.50:14550",
                ],
            ),
            (
                "v4-mapped loopback peer on loopback v6 bind",
                &[
                    "--mavlink-udp",
                    "[::1]:14550",
                    "--mavlink-peer",
                    "[::ffff:127.0.0.1]:14550",
                ],
            ),
            (
                "bench-hold with mavlink-udp",
                &["--bench-hold", "--mavlink-udp", "127.0.0.1:14550"],
            ),
            (
                "sysid 255 with mavlink-udp",
                &["--sysid", "255", "--mavlink-udp", "127.0.0.1:14550"],
            ),
        ];
        for (label, case) in rejected {
            assert!(
                parse_trunk_args(&argv(case)).is_err(),
                "expected rejection for {label}: {case:?}"
            );
        }
    }

    // spec: mavlink-edge / DirectBench current-boot domain and guarded-write epoch gating
    #[tokio::test(start_paused = true)]
    async fn guarded_write_boot_epoch_mismatch_abandons_and_resyncs_partial_write() {
        #[derive(Default)]
        struct GatedWriterState {
            /// `None` = allow full write, `Some(0)` = return Pending, `Some(k)` = write `k` bytes then return `Some(0)`.
            allow_bytes: Option<usize>,
            written: Vec<u8>,
            waker: Option<std::task::Waker>,
        }

        #[derive(Clone, Default)]
        struct GatedWriter(Arc<Mutex<GatedWriterState>>);

        impl AsyncWrite for GatedWriter {
            fn poll_write(
                self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                let mut g = self.0.lock().unwrap();
                match g.allow_bytes {
                    Some(0) => {
                        g.waker = Some(cx.waker().clone());
                        Poll::Pending
                    }
                    Some(k) => {
                        let n = k.min(buf.len());
                        g.written.extend_from_slice(&buf[..n]);
                        g.allow_bytes = Some(0);
                        Poll::Ready(Ok(n))
                    }
                    None => {
                        g.written.extend_from_slice(buf);
                        Poll::Ready(Ok(buf.len()))
                    }
                }
            }

            fn poll_flush(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }

            fn poll_shutdown(
                self: Pin<&mut Self>,
                _: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
        }

        let boot = Instant::now();
        let core = Arc::new(Mutex::new(CompanionTrunkCore::new(
            200_000,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        )));
        let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let hello1 = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame::current(0x1111_0001)),
            &mut wire_buf,
        )
        .unwrap()
        .to_vec();
        let hello2 = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame::current(0x2222_0002)),
            &mut wire_buf,
        )
        .unwrap()
        .to_vec();
        let hello3 = encode_mcu_frame(
            &McuFrame::Hello(HelloFrame::current(0x3333_0003)),
            &mut wire_buf,
        )
        .unwrap()
        .to_vec();
        core.lock().unwrap().ingest_rx_bytes(0, &hello1);
        let epoch0 = core.lock().unwrap().boot_session_epoch();

        // Case 1: Blocked before first byte; reboot arrives before TX opens -> BootEpochMismatch, 0 bytes written, resync stays false.
        let writer1 = GatedWriter::default();
        writer1.0.lock().unwrap().allow_bytes = Some(0);
        let (_purge_tx, mut purge_rx) = watch::channel(0u64);
        let (_stop_tx, mut stop_rx) = watch::channel(false);
        let core_clone = Arc::clone(&core);
        let mut w1 = writer1.clone();
        let h1 = tokio::spawn(async move {
            let mut need_resync = false;
            let outcome = write_frame_bounded(
                &mut w1,
                &[0x11, 0x22, 0x33, 0x00],
                Duration::from_millis(50),
                boot,
                &core_clone,
                &mut purge_rx,
                &mut stop_rx,
                &mut need_resync,
                Some(epoch0),
            )
            .await;
            (outcome, need_resync)
        });
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        assert!(!h1.is_finished());
        core.lock().unwrap().ingest_rx_bytes(1_000, &hello2);
        let epoch1 = core.lock().unwrap().boot_session_epoch();
        assert_ne!(epoch1, epoch0);
        let waker = {
            let mut g = writer1.0.lock().unwrap();
            g.allow_bytes = None;
            g.waker.take().expect("blocked writer waker")
        };
        waker.wake();
        let (outcome1, resync1) = h1.await.unwrap();
        assert_eq!(outcome1, WriteOutcome::BootEpochMismatch);
        assert!(!resync1, "no resync needed when zero bytes were written");
        assert!(writer1.0.lock().unwrap().written.is_empty());

        // Case 2: Partial write (2 bytes written before TX stalls), then reboot -> BootEpochMismatch, remaining bytes abandoned, resync = true.
        let writer2 = GatedWriter::default();
        writer2.0.lock().unwrap().allow_bytes = Some(2);
        let (_purge_tx2, mut purge_rx2) = watch::channel(0u64);
        let (_stop_tx2, mut stop_rx2) = watch::channel(false);
        let core_clone2 = Arc::clone(&core);
        let mut w2 = writer2.clone();
        let h2 = tokio::spawn(async move {
            let mut need_resync = false;
            let outcome = write_frame_bounded(
                &mut w2,
                &[0x44, 0x55, 0x66, 0x77, 0x00],
                Duration::from_millis(50),
                boot,
                &core_clone2,
                &mut purge_rx2,
                &mut stop_rx2,
                &mut need_resync,
                Some(epoch1),
            )
            .await;
            (outcome, need_resync)
        });
        for _ in 0..4 {
            tokio::task::yield_now().await;
        }
        assert!(!h2.is_finished());
        assert_eq!(writer2.0.lock().unwrap().written, vec![0x44, 0x55]);
        core.lock().unwrap().ingest_rx_bytes(2_000, &hello3);
        let epoch2 = core.lock().unwrap().boot_session_epoch();
        assert_ne!(epoch2, epoch1);
        let waker2 = {
            let mut g = writer2.0.lock().unwrap();
            g.allow_bytes = None;
            g.waker.take().expect("partial writer waker")
        };
        waker2.wake();
        let (outcome2, resync2) = h2.await.unwrap();
        assert_eq!(outcome2, WriteOutcome::BootEpochMismatch);
        assert!(resync2, "partial write must request 0x00 resync delimiter");
        assert_eq!(writer2.0.lock().unwrap().written, vec![0x44, 0x55]);

        // Case 3: Next write with matching epoch2 prepends 0x00 resync delimiter and succeeds.
        let (_purge_tx3, mut purge_rx3) = watch::channel(0u64);
        let (_stop_tx3, mut stop_rx3) = watch::channel(false);
        let mut w3 = writer2.clone();
        let mut need_resync = resync2;
        let outcome3 = write_frame_bounded(
            &mut w3,
            &[0xAA, 0xBB, 0x00],
            Duration::from_millis(50),
            boot,
            &core,
            &mut purge_rx3,
            &mut stop_rx3,
            &mut need_resync,
            Some(epoch2),
        )
        .await;
        assert_eq!(outcome3, WriteOutcome::Delivered);
        assert!(!need_resync);
        let mut expected_wire = vec![0x44, 0x55];
        expected_wire.extend_from_slice(&COBS_ABORT_RESYNC);
        expected_wire.extend_from_slice(&[0xAA, 0xBB, 0x00]);
        assert_eq!(writer2.0.lock().unwrap().written, expected_wire);
    }

    // spec: wire-link / Current-MCU-session command binding across boot, reset, and reseed
    // spec: crsf-mux / Bounded future-timestamp tolerance and rejection on CommandMux
    #[test]
    fn pre_reset_commands_cannot_hold_companion_autonomous_across_mcu_reset() {
        // 1. Literal #88 probe: pre-reset MCU running ~10 minutes ahead of companion (+600_000_000 us).
        //    Command staged at S = 1_059_755 (span_from_t4 = 59_755 -> skew_bound = 6, guard = 31 ->
        //    producer_mcu_us = 601_059_724) and encoded at S + 190_000 arrives on a freshly reset MCU
        //    at rx_us = 150_000. Both McuTrunkEndpoint and direct CommandMux ingestion must keep
        //    the reset MCU in McuFailsafe rather than holding CompanionAutonomous.
        let mut comp = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut mcu_old = McuTrunkEndpoint::<8>::with_session_nonce(0x1111_0001);
        let mut comp_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

        let mcu_old_hello = mcu_old.encode_hello(600_999_000, &mut mcu_buf).unwrap();
        comp.ingest_rx_bytes(999_000, mcu_old_hello);

        let ping1 = comp.encode_ping(1_000_000, &mut comp_buf).unwrap();
        let _ = mcu_old.ingest_rx_bytes(601_000_000, ping1);
        let pong1 = mcu_old
            .encode_next_pong(601_000_000, &mut mcu_buf)
            .unwrap()
            .unwrap();
        comp.ingest_rx_bytes(1_000_000, pong1);
        // Keep transport RX fresh before reset (as 250 Hz telemetry does) while the producer sits
        // idle for 190 ms after staging at S.
        let telem_pre_reset = mcu_old
            .encode_telemetry(
                sample_mcu_telemetry(601_150_000, ControlAuthority::CompanionAutonomous, 0, 0),
                &mut mcu_buf,
            )
            .unwrap();
        comp.ingest_rx_bytes(1_150_000, telem_pre_reset);

        let staged_s = 1_059_755_u64;
        let encoded_at = staged_s + 190_000;
        let pre_reset_wire = comp
            .encode_command_staged(
                encoded_at,
                staged_s,
                staged_s,
                CompanionMode::HoldPosition,
                &mut comp_buf,
            )
            .unwrap()
            .expect("pre-reset command encodes under old lock");
        let CompanionFrame::Command(pre_reset_cmd) =
            decode_companion_frame(pre_reset_wire).unwrap()
        else {
            panic!("expected CompanionCommand");
        };
        assert_eq!(pre_reset_cmd.producer_mcu_us, 601_059_724);

        let mut mcu_new = McuTrunkEndpoint::<8>::with_session_nonce(0x2222_0002);
        let mut mux_new = CommandMux::new();
        let rx_step = mcu_new.ingest_rx_bytes(150_000, pre_reset_wire);
        assert_eq!(rx_step.latest_command, None);
        assert_eq!(rx_step.valid_frames, 0);
        if let Some((cmd_rx_us, cmd)) = rx_step.latest_command {
            mux_new.update_companion_command(cmd_rx_us, cmd);
        }
        assert_eq!(
            mux_new.step(150_000).authority(),
            ControlAuthority::McuFailsafe
        );
        // Defense-in-depth: even if delivered directly to CommandMux, 601_059_724 vs 150_000 is rejected.
        mux_new.update_companion_command(150_000, pre_reset_cmd);
        assert_eq!(
            mux_new.step(150_000).authority(),
            ControlAuthority::McuFailsafe
        );

        // 2. Queued pre-reset periodic Hello followed by an otherwise-fresh pre-reset command
        //    (producer_mcu_us = 149_000 arriving at post-reset rx_us = 150_000) must be rejected
        //    without advancing last_cmd_seq or refreshing liveness, and a valid new-session command
        //    must recover cleanly.
        let mut comp2 = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut mcu_boot1 = McuTrunkEndpoint::<8>::with_session_nonce(0xAAAA_0001);
        let h1 = mcu_boot1.encode_hello(99_000, &mut mcu_buf).unwrap();
        comp2.ingest_rx_bytes(99_000, h1);
        let p1 = comp2.encode_ping(100_000, &mut comp_buf).unwrap();
        let _ = mcu_boot1.ingest_rx_bytes(100_000, p1);
        let po1 = mcu_boot1
            .encode_next_pong(100_000, &mut mcu_buf)
            .unwrap()
            .unwrap();
        comp2.ingest_rx_bytes(100_000, po1);

        let mut old_hello_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let old_hello_wire = comp2.encode_hello(149_000, &mut old_hello_buf).unwrap();
        // span_from_t4 = 49_030 -> skew_bound = 5 -> guard = 30 -> producer_mcu_us = 149_000 exact
        let mut old_cmd_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let old_cmd_wire = comp2
            .encode_command_staged(
                149_030,
                149_030,
                149_030,
                CompanionMode::HoldPosition,
                &mut old_cmd_buf,
            )
            .unwrap()
            .expect("pre-reset low-uptime command encodes");
        let CompanionFrame::Command(old_cmd) = decode_companion_frame(old_cmd_wire).unwrap() else {
            panic!("expected CompanionCommand");
        };
        assert_eq!(old_cmd.producer_mcu_us, 149_000);

        // MCU warm-resets with a fresh session_nonce.
        let mut mcu_boot2 = McuTrunkEndpoint::<8>::with_session_nonce(0xBBBB_0002);
        let mut mux_boot2 = CommandMux::new();
        let hello_step = mcu_boot2.ingest_rx_bytes(149_500, old_hello_wire);
        assert_eq!(hello_step.hellos_received, 1);
        let ok_after_hello = mcu_boot2.rx_frames_ok();

        let bad_cmd_step = mcu_boot2.ingest_rx_bytes(150_000, old_cmd_wire);
        assert_eq!(bad_cmd_step.latest_command, None);
        assert_eq!(bad_cmd_step.valid_frames, 0);
        assert_eq!(bad_cmd_step.latest_transport_rx_mcu_us, None);
        assert_eq!(mcu_boot2.rx_frames_ok(), ok_after_hello);
        assert_eq!(
            mux_boot2.step(150_000).authority(),
            ControlAuthority::McuFailsafe
        );

        // Recovery: companion ingests new MCU Hello, re-locks ClockSync, and sends a new-session command.
        let h2 = mcu_boot2.encode_hello(160_000, &mut mcu_buf).unwrap();
        comp2.ingest_rx_bytes(160_000, h2);
        assert_eq!(
            comp2
                .encode_command(161_000, CompanionMode::HoldPosition, &mut comp_buf)
                .unwrap(),
            None,
            "commands stay gated until ClockSync re-locks on the new session"
        );

        let p2 = comp2.encode_ping(170_000, &mut comp_buf).unwrap();
        let _ = mcu_boot2.ingest_rx_bytes(170_000, p2);
        let po2 = mcu_boot2
            .encode_next_pong(170_000, &mut mcu_buf)
            .unwrap()
            .unwrap();
        comp2.ingest_rx_bytes(170_000, po2);

        let fresh_wire = comp2
            .encode_command(180_000, CompanionMode::HoldPosition, &mut comp_buf)
            .unwrap()
            .expect("new-session command encodes after new Hello and ClockSync lock");
        let fresh_step = mcu_boot2.ingest_rx_bytes(180_000, fresh_wire);
        let (rx_us, fresh_cmd) = fresh_step
            .latest_command
            .expect("new-session command accepted");
        assert_eq!(rx_us, 180_000);
        mux_boot2.update_companion_command(rx_us, fresh_cmd);
        assert_eq!(
            mux_boot2.step(180_000).authority(),
            ControlAuthority::CompanionAutonomous
        );

        // 3. `invalidate_clock_session` on telemetry uptime regression (without an MCU Hello yet)
        //    MUST clear `peer_hello` and withhold commands even if a new Pong re-locks ClockSync,
        //    until the new MCU `HelloFrame` arrives with the new `session_nonce`.
        let regressed_telem = encode_mcu_frame(
            &McuFrame::Telemetry(sample_mcu_telemetry(
                50_000,
                ControlAuthority::McuFailsafe,
                0,
                0,
            )),
            &mut mcu_buf,
        )
        .unwrap();
        comp2.ingest_rx_bytes(190_000, regressed_telem);
        assert_eq!(comp2.peer_hello(), None);

        let mut mcu_boot3 = McuTrunkEndpoint::<8>::with_session_nonce(0xCCCC_0003);
        let p3 = comp2.encode_ping(200_000, &mut comp_buf).unwrap();
        let _ = mcu_boot3.ingest_rx_bytes(60_000, p3);
        let po3 = mcu_boot3
            .encode_next_pong(60_000, &mut mcu_buf)
            .unwrap()
            .unwrap();
        comp2.ingest_rx_bytes(200_000, po3);
        assert!(comp2.snapshot(200_000).clock_locked);
        assert_eq!(
            comp2
                .encode_command(201_000, CompanionMode::HoldPosition, &mut comp_buf)
                .unwrap(),
            None,
            "commands must remain withheld after clock-session invalidation until a new MCU Hello arrives"
        );
        let h3 = mcu_boot3.encode_hello(62_000, &mut mcu_buf).unwrap();
        comp2.ingest_rx_bytes(202_000, h3);
        // New boot session_nonce (`0xCCCC_0003 != 0xBBBB_0002`) also triggers boot-session
        // invalidation (#89), so a post-Hello Ping/Pong re-locks ClockSync for boot 3.
        assert!(!comp2.snapshot(202_000).clock_locked);
        let p3_post = comp2.encode_ping(202_500, &mut comp_buf).unwrap();
        let _ = mcu_boot3.ingest_rx_bytes(62_500, p3_post);
        let po3_post = mcu_boot3
            .encode_next_pong(62_500, &mut mcu_buf)
            .unwrap()
            .unwrap();
        comp2.ingest_rx_bytes(202_500, po3_post);
        assert!(comp2.snapshot(202_500).clock_locked);
        let recovered_wire = comp2
            .encode_command(203_000, CompanionMode::HoldPosition, &mut comp_buf)
            .unwrap()
            .expect("commands resume once new MCU Hello and post-Hello Pong lock boot 3");
        let CompanionFrame::Command(recovered_cmd) =
            decode_companion_frame(recovered_wire).unwrap()
        else {
            panic!("expected CompanionCommand");
        };
        assert_eq!(recovered_cmd.mcu_session_nonce, 0xCCCC_0003);

        // Same-boot Stale blackout clears `peer_hello`, withholds commands even after Pong re-lock,
        // and resumes immediately when the same-boot Hello returns (no redundant boot invalidation).
        comp2.expire_if_stale(500_000);
        assert_eq!(comp2.peer_hello(), None);
        let p_stale = comp2.encode_ping(501_000, &mut comp_buf).unwrap();
        let _ = mcu_boot3.ingest_rx_bytes(361_000, p_stale);
        let po_stale = mcu_boot3
            .encode_next_pong(361_000, &mut mcu_buf)
            .unwrap()
            .unwrap();
        comp2.ingest_rx_bytes(501_000, po_stale);
        assert!(comp2.snapshot(501_000).clock_locked);
        assert_eq!(
            comp2
                .encode_command(502_000, CompanionMode::HoldPosition, &mut comp_buf)
                .unwrap(),
            None
        );
        let h3_same = mcu_boot3.encode_hello(362_000, &mut mcu_buf).unwrap();
        comp2.ingest_rx_bytes(502_000, h3_same);
        let resumed_wire = comp2
            .encode_command(503_000, CompanionMode::HoldPosition, &mut comp_buf)
            .unwrap()
            .expect("same-boot Hello restores peer_hello without clearing ClockSync lock");
        let CompanionFrame::Command(resumed_cmd) = decode_companion_frame(resumed_wire).unwrap()
        else {
            panic!("expected CompanionCommand");
        };
        assert_eq!(resumed_cmd.mcu_session_nonce, 0xCCCC_0003);
    }

    // spec: wire-link / Current-MCU-session command binding across boot, reset, and reseed
    // spec: wire-link / Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
    #[tokio::test(start_paused = true)]
    async fn pre_hello_pong_cannot_pair_with_first_hello_boot_nonce_including_writer_retry() {
        // 1. Literal-time unit probe matching PR #143 round-1 review finding:
        //    boot A's Hello is missed, boot A answers Ping/Pong at 50_000 (offset 0), HoldPosition
        //    is staged at 51_000 and producer stops; MCU resets at companion 60_000 to boot B
        //    (nonce 22); boot B's first-ever Hello arrives at companion 160_000 (boot B uptime
        //    100_000, < 200_000 stale timeout) before any boot B Pong.
        {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut ep_a = McuTrunkEndpoint::<8>::with_session_nonce(11);
            let mut ep_b = McuTrunkEndpoint::<8>::with_session_nonce(22);
            let mut mux_b = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut comp_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Miss boot A's Hello; accept boot A Pong with all four timestamps at 50_000.
            let ping_a = core.encode_ping(50_000, &mut comp_buf).unwrap();
            let _ = ep_a.ingest_rx_bytes(50_000, ping_a);
            let pong_a = ep_a
                .encode_next_pong(50_000, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(50_000, pong_a);
            assert!(core.snapshot(50_000).clock_locked);

            // Also leave a pre-Hello Ping #2 in flight at 55_000 so we verify first-Hello clears
            // pre-Hello ping correlations too.
            let ping_pre_hello = core.encode_ping(55_000, &mut comp_buf).unwrap();
            let _ = ep_a.ingest_rx_bytes(55_000, ping_pre_hello);
            let pong_pre_hello_wire = ep_a
                .encode_next_pong(55_000, &mut mcu_buf)
                .unwrap()
                .unwrap()
                .to_vec();

            // Stage HoldPosition at 51_000: withheld across all 3 encoding entry points because no
            // MCU Hello has arrived yet.
            assert_eq!(
                core.encode_command_staged(
                    51_000,
                    51_000,
                    51_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf
                )
                .unwrap(),
                None
            );
            assert_eq!(
                core.encode_command(51_000, CompanionMode::HoldPosition, &mut comp_buf)
                    .unwrap(),
                None
            );
            assert_eq!(
                core.encode_command_with_source(
                    51_000,
                    51_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf
                )
                .unwrap(),
                None
            );

            // Reset at companion 60_000; first-ever Hello from boot B (nonce 22, uptime 100_000)
            // arrives at companion 160_000 (gap 110_000 < 200_000 stale timeout).
            let hello_b = ep_b.encode_hello(100_000, &mut mcu_buf).unwrap();
            core.ingest_rx_bytes(160_000, hello_b);
            assert!(!core.snapshot(160_000).clock_locked);
            assert_eq!(core.peer_hello().map(|h| h.session_nonce), Some(22));

            // All 3 encoding entry points MUST withhold before a boot-B Pong locks ClockSync.
            assert_eq!(
                core.encode_command_staged(
                    160_000,
                    51_000,
                    51_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf,
                )
                .unwrap(),
                None
            );
            assert_eq!(
                core.encode_command(160_000, CompanionMode::HoldPosition, &mut comp_buf)
                    .unwrap(),
                None
            );
            assert_eq!(
                core.encode_command_with_source(
                    160_000,
                    51_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf,
                )
                .unwrap(),
                None
            );

            // A delayed Pong replying to pre-Hello Ping #2 must be rejected as unmatched and keep
            // ClockSync unlocked.
            core.ingest_rx_bytes(160_500, &pong_pre_hello_wire);
            assert!(!core.snapshot(160_500).clock_locked);
            assert_eq!(core.snapshot(160_500).unmatched_pongs, 1);

            // Now correlate a fresh Ping/Pong with boot B at companion 165_000 (boot B uptime
            // 105_000 -> offset -60_000).
            let ping_b = core.encode_ping(165_000, &mut comp_buf).unwrap();
            let _ = ep_b.ingest_rx_bytes(105_000, ping_b);
            let pong_b = ep_b
                .encode_next_pong(105_000, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(165_000, pong_b);
            assert!(core.snapshot(165_000).clock_locked);
            assert_eq!(core.snapshot(165_000).offset_us, Some(-60_000));

            // Even after re-lock, the old pre-boot-B stage at 51_000 stays withheld (lower-bound
            // timestamp under boot B's -60_000 offset is negative), so boot B stays in McuFailsafe
            // at uptime 191_001.
            assert_eq!(
                core.encode_command_staged(
                    165_000,
                    51_000,
                    51_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf,
                )
                .unwrap(),
                None
            );
            assert_eq!(
                mux_b.step(191_001).authority(),
                ControlAuthority::McuFailsafe
            );

            // Fresh post-lock commands succeed across all 3 encoding entry points with boot B's
            // nonce (22) and are accepted by ep_b + mux_b.
            let fresh_staged = core
                .encode_command_staged(
                    166_000,
                    166_000,
                    166_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf,
                )
                .unwrap()
                .expect("fresh encode_command_staged succeeds after boot-B Hello + Pong");
            let step_staged = ep_b.ingest_rx_bytes(106_000, fresh_staged);
            let (rx1, cmd1) = step_staged.latest_command.unwrap();
            assert_eq!(cmd1.mcu_session_nonce, 22);
            mux_b.update_companion_command(rx1, cmd1);
            assert_eq!(
                mux_b.step(106_000).authority(),
                ControlAuthority::CompanionAutonomous
            );

            let fresh_cmd = core
                .encode_command(167_000, CompanionMode::HoldPosition, &mut comp_buf)
                .unwrap()
                .expect("fresh encode_command succeeds after boot-B Hello + Pong");
            let cmd2 = ep_b
                .ingest_rx_bytes(107_000, fresh_cmd)
                .latest_command
                .unwrap()
                .1;
            assert_eq!(cmd2.mcu_session_nonce, 22);

            let fresh_src = core
                .encode_command_with_source(
                    168_000,
                    168_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf,
                )
                .unwrap()
                .expect("fresh encode_command_with_source succeeds after boot-B Hello + Pong");
            let cmd3 = ep_b
                .ingest_rx_bytes(108_000, fresh_src)
                .latest_command
                .unwrap()
                .1;
            assert_eq!(cmd3.mcu_session_nonce, 22);
        }

        // 2. Round-2 literal-time high-uptime (`601_000_000 us`) probe across all 4 combinations
        //    of unbound boot-A Pong/Telemetry (plus coalesced `[Telemetry(A), Hello(B)]`) and
        //    boot-B Telemetry-before-Pong vs Pong-first: first-ever Hello from boot B (nonce 22,
        //    uptime `100_000`) retires unbound boot-A uptime/telemetry history alongside the clock
        //    lock and pre-Hello pings, so ONE post-Hello Ping/Pong locks at `-60_000` without
        //    discarding boot B's Hello, the old stage from `51_000` stays withheld, and the first
        //    fresh command at `166_000` reaches boot B with nonce 22 without waiting for a second
        //    periodic Hello; genuine post-identification regression still invalidates the boot.
        for (a_via_telemetry, a_coalesced_with_b_hello, b_telem_before_pong) in [
            (false, false, false),
            (false, false, true),
            (true, false, false),
            (true, false, true),
            (true, true, false),
        ] {
            let mut core =
                CompanionTrunkCore::new(200_000, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US);
            let mut ep_a = McuTrunkEndpoint::<8>::with_session_nonce(11);
            let mut ep_b = McuTrunkEndpoint::<8>::with_session_nonce(22);
            let mut mux_b = CommandMux::with_rc_policy(VehicleDomain::Rover, RcPolicy::Optional);
            let mut comp_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Miss boot A's Hello; establish high pre-Hello boot-A uptime (`601_000_000 us`) via
            // Pong or Telemetry and keep a pre-Hello Ping in flight at 55_000.
            let ping_a = core.encode_ping(50_000, &mut comp_buf).unwrap();
            let _ = ep_a.ingest_rx_bytes(601_000_000, ping_a);
            let pong_a_wire = ep_a
                .encode_next_pong(601_000_000, &mut mcu_buf)
                .unwrap()
                .unwrap()
                .to_vec();
            let telem_a =
                sample_mcu_telemetry(601_000_000, ControlAuthority::CompanionAutonomous, 0, 0);
            let telem_a_wire = ep_a
                .encode_telemetry(telem_a, &mut mcu_buf)
                .unwrap()
                .to_vec();

            if !a_via_telemetry {
                core.ingest_rx_bytes(50_000, &pong_a_wire);
                assert!(core.snapshot(50_000).clock_locked);
            } else if !a_coalesced_with_b_hello {
                assert_eq!(core.ingest_rx_bytes(50_000, &telem_a_wire), Some(telem_a));
                assert_eq!(
                    core.snapshot(50_000).mcu_domain,
                    Some(VehicleDomain::Quadcopter)
                );
            }

            let ping_pre = core.encode_ping(55_000, &mut comp_buf).unwrap();
            let _ = ep_a.ingest_rx_bytes(601_005_000, ping_pre);
            let pong_pre_wire = ep_a
                .encode_next_pong(601_005_000, &mut mcu_buf)
                .unwrap()
                .unwrap()
                .to_vec();

            // Reset at companion 60_000; boot B sends its first-ever Hello (nonce 22, uptime
            // 100_000) at companion 160_000 (< 200_000 stale timeout).
            let hello_b_wire = ep_b.encode_hello(100_000, &mut mcu_buf).unwrap().to_vec();
            if a_coalesced_with_b_hello {
                let mut coalesced = Vec::new();
                coalesced.extend_from_slice(&telem_a_wire);
                coalesced.extend_from_slice(&hello_b_wire);
                assert_eq!(core.ingest_rx_bytes(160_000, &coalesced), None);
            } else {
                assert_eq!(core.ingest_rx_bytes(160_000, &hello_b_wire), None);
            }
            let s_after_hello = core.snapshot(160_000);
            assert!(!s_after_hello.clock_locked);
            assert_eq!(s_after_hello.mcu_domain, None);
            assert_eq!(s_after_hello.mcu_param_status, None);
            assert_eq!(core.peer_hello().map(|h| h.session_nonce), Some(22));

            // Delayed Pong for pre-Hello Ping #2 must be rejected as unmatched.
            core.ingest_rx_bytes(160_500, &pong_pre_wire);
            assert!(!core.snapshot(160_500).clock_locked);
            assert_eq!(core.snapshot(160_500).unmatched_pongs, 1);

            if b_telem_before_pong {
                let telem_b = sample_mcu_telemetry(101_000, ControlAuthority::McuFailsafe, 0, 0);
                let telem_b_wire = ep_b.encode_telemetry(telem_b, &mut mcu_buf).unwrap();
                assert_eq!(core.ingest_rx_bytes(161_000, telem_b_wire), Some(telem_b));
                // Unbound boot-A 601_000_000 uptime was retired, so boot B's 101_000 telemetry
                // must NOT falsely regress or discard boot B's peer_hello!
                assert_eq!(core.peer_hello().map(|h| h.session_nonce), Some(22));
            }

            // ONE post-Hello Ping/Pong at companion 165_000 (boot B uptime 105_000 -> -60_000).
            let ping_b = core.encode_ping(165_000, &mut comp_buf).unwrap();
            let _ = ep_b.ingest_rx_bytes(105_000, ping_b);
            let pong_b = ep_b
                .encode_next_pong(105_000, &mut mcu_buf)
                .unwrap()
                .unwrap();
            core.ingest_rx_bytes(165_000, pong_b);
            assert!(core.snapshot(165_000).clock_locked);
            assert_eq!(core.snapshot(165_000).offset_us, Some(-60_000));
            assert_eq!(
                core.peer_hello().map(|h| h.session_nonce),
                Some(22),
                "boot B Pong must not falsely regress against retired pre-Hello boot A uptime"
            );

            // Old stage from 51_000 remains withheld after re-lock.
            assert_eq!(
                core.encode_command_staged(
                    165_000,
                    51_000,
                    51_000,
                    CompanionMode::HoldPosition,
                    &mut comp_buf,
                )
                .unwrap(),
                None
            );

            // First fresh HoldPosition at 166_000 reaches boot B with nonce 22 immediately,
            // without waiting for any second periodic Hello!
            let fresh_b = core
                .encode_command(166_000, CompanionMode::HoldPosition, &mut comp_buf)
                .unwrap()
                .expect("first fresh command must encode after single post-Hello Ping/Pong");
            let (rx_b, cmd_b) = ep_b
                .ingest_rx_bytes(106_000, fresh_b)
                .latest_command
                .unwrap();
            assert_eq!(cmd_b.mcu_session_nonce, 22);
            mux_b.update_companion_command(rx_b, cmd_b);
            assert_eq!(
                mux_b.step(106_000).authority(),
                ControlAuthority::CompanionAutonomous
            );

            // Genuine post-identification regression (uptime drops 105_000 -> 1_000) STILL triggers
            // boot invalidation and clears `peer_hello`.
            let reg_telem = sample_mcu_telemetry(1_000, ControlAuthority::McuFailsafe, 0, 0);
            let reg_wire = encode_mcu_frame(&McuFrame::Telemetry(reg_telem), &mut mcu_buf).unwrap();
            let _ = core.ingest_rx_bytes(170_000, reg_wire);
            assert_eq!(core.peer_hello(), None);
            assert!(!core.snapshot(170_000).clock_locked);
        }

        // 3. Async `spawn_companion_trunk_io` writer-retry regression test covering both low
        //    (`50_000 us`) and high (`601_000_000 us`) missed-boot-A-Hello -> boot-A-Pong -> stage
        //    -> boot-B-Hello wake -> writer retry -> single post-Hello boot-B-Pong re-lock ->
        //    fresh stage recovery without waiting for a second periodic Hello.
        for boot_a_uptime_us in [50_000_u64, 601_000_000_u64] {
            let boot = Instant::now();
            let (comp_side, mcu_side) = tokio::io::duplex(4096);
            let (comp_rx, comp_tx) = tokio::io::split(comp_side);
            let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

            let cfg = TrunkConfig {
                ping_interval_us: 25_000,
                command_interval_us: 20_000,
                stale_timeout_us: 200_000,
                ..TrunkConfig::default()
            };
            let handle = spawn_companion_trunk_io(comp_rx, comp_tx, cfg).unwrap();

            let mut ep_a = McuTrunkEndpoint::<8>::with_session_nonce(11);
            let mut ep_b = McuTrunkEndpoint::<8>::with_session_nonce(22);
            let mut rx_buf = [0u8; 512];
            let mut wire_buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Advance to companion 50_000 us and answer boot A's Ping WITHOUT sending boot A's Hello.
            tokio::time::advance(Duration::from_millis(50)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let n = mcu_rx.read(&mut rx_buf).await.unwrap();
            let _ = ep_a.ingest_rx_bytes(boot_a_uptime_us, &rx_buf[..n]);
            while ep_a.has_pending_pong() {
                let len = ep_a
                    .encode_next_pong(boot_a_uptime_us, &mut wire_buf)
                    .unwrap()
                    .unwrap()
                    .len();
                mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
            }
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert!(handle.latest_health().clock_locked);

            // Stage HoldPosition at 51_000 us and stop producing: withheld because no Hello yet.
            tokio::time::advance(Duration::from_millis(1)).await;
            assert!(handle.set_command_mode(CompanionMode::HoldPosition));
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            assert_eq!(handle.latest_health().tx_commands_sent, 0);

            // Advance to companion 160_000 us (< 200_000 stale timeout from 50_000) and deliver
            // boot B's first-ever Hello (nonce 22, uptime 100_000): wakes writer_task retry, which
            // MUST NOT emit the old stage paired with boot A's clock!
            tokio::time::advance(Duration::from_millis(109)).await;
            let hlen = ep_b.encode_hello(100_000, &mut wire_buf).unwrap().len();
            mcu_tx.write_all(&wire_buf[..hlen]).await.unwrap();
            for _ in 0..10 {
                tokio::task::yield_now().await;
            }
            assert!(!handle.latest_health().clock_locked);
            assert_eq!(handle.latest_health().tx_commands_sent, 0);

            // Drain any pre-Hello Pings sitting in the duplex buffer, then answer the next fresh
            // post-Hello Ping using exact paused-clock elapsed time minus 60_000 (offset -60_000).
            while let Ok(Ok(drained)) =
                tokio::time::timeout(Duration::from_millis(1), mcu_rx.read(&mut rx_buf)).await
            {
                if drained == 0 {
                    break;
                }
            }
            tokio::time::advance(Duration::from_millis(25)).await;
            for _ in 0..6 {
                tokio::task::yield_now().await;
            }
            let n2 = mcu_rx.read(&mut rx_buf).await.unwrap();
            let b_pong_mcu_us = elapsed_us(boot) - 60_000;
            let _ = ep_b.ingest_rx_bytes(b_pong_mcu_us, &rx_buf[..n2]);
            while ep_b.has_pending_pong() {
                let len = ep_b
                    .encode_next_pong(b_pong_mcu_us, &mut wire_buf)
                    .unwrap()
                    .unwrap()
                    .len();
                mcu_tx.write_all(&wire_buf[..len]).await.unwrap();
            }
            for _ in 0..10 {
                tokio::task::yield_now().await;
            }
            assert!(handle.latest_health().clock_locked);
            assert_eq!(handle.latest_health().offset_us, Some(-60_000));
            // Old stage from companion 51_000 still stays withheld after re-lock!
            assert_eq!(handle.latest_health().tx_commands_sent, 0);

            // A fresh stage after re-lock delivers immediately with boot B's session_nonce (22)
            // without waiting for another periodic Hello.
            assert!(handle.set_command_mode(CompanionMode::HoldPosition));
            for _ in 0..10 {
                tokio::task::yield_now().await;
            }
            assert_eq!(handle.latest_health().tx_commands_sent, 1);
            let n3 = mcu_rx.read(&mut rx_buf).await.unwrap();
            let b_cmd_rx_us = elapsed_us(boot) - 60_000;
            let step_b = ep_b.ingest_rx_bytes(b_cmd_rx_us, &rx_buf[..n3]);
            let (_, delivered_cmd) = step_b
                .latest_command
                .expect("fresh stage must reach boot B after re-lock");
            assert_eq!(delivered_cmd.mcu_session_nonce, 22);

            let _ = handle.shutdown().await;
        }
    }

    // spec: wire-link / Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
    #[tokio::test(start_paused = true)]
    async fn wire_v6_joint_telemetry_and_legged_modes_round_trip_over_duplex_after_clock_lock() {
        use bbwire::{LeggedJointTargets, MAX_JOINTS, McuTrunkEndpoint, pack_i16_slab_le};

        const MCU_CLOCK_OFFSET_US: u64 = 260_000;
        const MCU_TURNAROUND_US: u64 = 50;
        const WIRE_RTT_STEP_US: u64 = 200;

        async fn flush_queued_pongs(
            ep: &mut McuTrunkEndpoint<8>,
            mcu_tx_us: u64,
            out_buf: &mut [u8; MAX_WIRE_FRAME_LEN],
            mcu_tx: &mut tokio::io::WriteHalf<tokio::io::DuplexStream>,
        ) {
            let mut pongs = Vec::new();
            while let Ok(Some(pong_wire)) = ep.encode_next_pong(mcu_tx_us, out_buf) {
                pongs.extend_from_slice(pong_wire);
            }
            if !pongs.is_empty() {
                tokio::time::advance(Duration::from_micros(WIRE_RTT_STEP_US)).await;
                mcu_tx.write_all(&pongs).await.unwrap();
                for _ in 0..6 {
                    tokio::task::yield_now().await;
                }
            }
        }

        let boot = Instant::now();
        let (comp_side, mcu_side) = tokio::io::duplex(8192);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let cfg = TrunkConfig {
            ping_interval_us: 10_000,
            command_interval_us: 10_000,
            ..TrunkConfig::default()
        };
        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, cfg).unwrap();

        let injected_jt = JointTelemetry {
            uptime_us: 250_000,
            active_mask: 0x0FFF,
            pos_le: pack_i16_slab_le(&[1_000; MAX_JOINTS]),
            vel_le: pack_i16_slab_le(&[-500; MAX_JOINTS]),
            trq_le: pack_i16_slab_le(&[250; MAX_JOINTS]),
            kp_scale: [128; MAX_JOINTS],
            kd_scale: [240; MAX_JOINTS],
            vbus_mv: [19_450, 19_380],
            temp_c: [34; MAX_JOINTS],
            fault: [0; MAX_JOINTS],
        };
        let mut ep = McuTrunkEndpoint::<8>::with_session_nonce(77);
        let mut out_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rx_buf = [0u8; 2048];

        // 1. Send MCU Hello + JointTelemetry, and reply to every queued companion Ping on the
        //    paused clock until ClockSync locks and JointTelemetry is decoded.
        let hello_wire = ep.encode_hello(240_000, &mut out_buf).unwrap();
        mcu_tx.write_all(hello_wire).await.unwrap();
        let jt_wire = ep
            .encode_joint_telemetry(injected_jt, &mut out_buf)
            .unwrap();
        mcu_tx.write_all(jt_wire).await.unwrap();
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }

        let mut locked = false;
        for _ in 0..40 {
            if let Ok(read_res) =
                tokio::time::timeout(Duration::from_millis(5), mcu_rx.read(&mut rx_buf)).await
            {
                let n = read_res.unwrap();
                if n == 0 {
                    break;
                }
                let mcu_rx_us = MCU_CLOCK_OFFSET_US + elapsed_us(boot);
                let _ = ep.ingest_rx_bytes(mcu_rx_us, &rx_buf[..n]);
                flush_queued_pongs(
                    &mut ep,
                    mcu_rx_us + MCU_TURNAROUND_US,
                    &mut out_buf,
                    &mut mcu_tx,
                )
                .await;
            }
            if handle.latest_health().clock_locked
                && handle.latest_joint_telemetry() == Some(injected_jt)
            {
                locked = true;
                break;
            }
        }
        assert!(
            locked,
            "trunk must lock ClockSync and decode JointTelemetry"
        );
        assert_eq!(handle.latest_health().offset_us, Some(259_925));
        assert_eq!(handle.latest_joint_telemetry(), Some(injected_jt));

        // 2. Stage LeggedJointTargets and verify the MCU endpoint receives it intact.
        let targets = LeggedJointTargets {
            active_mask: 0x1FFF,
            pos_le: pack_i16_slab_le(&[-2_048; MAX_JOINTS]),
            vel_le: pack_i16_slab_le(&[128; MAX_JOINTS]),
            trq_le: pack_i16_slab_le(&[0; MAX_JOINTS]),
            kp_scale: [120; MAX_JOINTS],
            kd_scale: [220; MAX_JOINTS],
        };
        assert!(handle.set_command_mode(CompanionMode::LeggedJointTargets(targets)));
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }
        let mut got_targets = false;
        for _ in 0..40 {
            if let Ok(read_res) =
                tokio::time::timeout(Duration::from_millis(5), mcu_rx.read(&mut rx_buf)).await
            {
                let n = read_res.unwrap();
                if n == 0 {
                    break;
                }
                let mcu_rx_us = MCU_CLOCK_OFFSET_US + elapsed_us(boot);
                let step = ep.ingest_rx_bytes(mcu_rx_us, &rx_buf[..n]);
                flush_queued_pongs(
                    &mut ep,
                    mcu_rx_us + MCU_TURNAROUND_US,
                    &mut out_buf,
                    &mut mcu_tx,
                )
                .await;
                if let Some((_, delivered)) = step.latest_command
                    && delivered.mode == CompanionMode::LeggedJointTargets(targets)
                {
                    assert_eq!(delivered.mcu_session_nonce, 77);
                    got_targets = true;
                    break;
                }
            }
        }
        assert!(got_targets, "MCU endpoint must receive LeggedJointTargets");

        // 3. Stage BellyFlopPerch and verify the MCU endpoint receives it intact.
        assert!(handle.set_command_mode(CompanionMode::BellyFlopPerch));
        for _ in 0..6 {
            tokio::task::yield_now().await;
        }
        let mut got_perch = false;
        for _ in 0..40 {
            if let Ok(read_res) =
                tokio::time::timeout(Duration::from_millis(5), mcu_rx.read(&mut rx_buf)).await
            {
                let n = read_res.unwrap();
                if n == 0 {
                    break;
                }
                let mcu_rx_us = MCU_CLOCK_OFFSET_US + elapsed_us(boot);
                let step = ep.ingest_rx_bytes(mcu_rx_us, &rx_buf[..n]);
                flush_queued_pongs(
                    &mut ep,
                    mcu_rx_us + MCU_TURNAROUND_US,
                    &mut out_buf,
                    &mut mcu_tx,
                )
                .await;
                if let Some((_, delivered)) = step.latest_command
                    && delivered.mode == CompanionMode::BellyFlopPerch
                {
                    assert_eq!(delivered.mcu_session_nonce, 77);
                    got_perch = true;
                    break;
                }
            }
        }
        assert!(got_perch, "MCU endpoint must receive BellyFlopPerch");

        let _ = handle.shutdown().await;
    }

    // spec: wire-link / Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
    #[test]
    fn existing_serial_builder_and_cli_support_ttyama3_and_ttyama2_at_3mbps_hardware_flow_control()
    {
        // Default CLI behavior preserved (`/dev/ttyAMA3` @ `921_600`).
        let def = parse_trunk_args(&[]).unwrap();
        assert_eq!(def.serial_port, "/dev/ttyAMA3");
        assert_eq!(def.baud_rate, 921_600);

        // Both named CM5 hardware-flow-controlled paths configure cleanly at 3_000_000 bps.
        for port in ["/dev/ttyAMA3", "/dev/ttyAMA2"] {
            let args = vec![
                "--serial-port".to_string(),
                port.to_string(),
                "--baud".to_string(),
                "3000000".to_string(),
            ];
            let cfg = parse_trunk_args(&args).unwrap();
            assert_eq!(cfg.serial_port, port);
            assert_eq!(cfg.baud_rate, 3_000_000);
            let builder = build_serial_port_builder(&cfg).unwrap();
            let debug_repr = format!("{builder:?}");
            assert!(debug_repr.contains(port));
            assert!(debug_repr.contains("3000000"));
            assert!(debug_repr.contains("Hardware"));
        }

        // Out-of-range baud still fails closed.
        let bad = parse_trunk_args(&["--baud".to_string(), "3000001".to_string()]);
        assert!(bad.is_err());
    }

    // spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
    #[test]
    fn companion_arm_request_preserves_intent_timestamp_handles_pong_loss_and_recovers_wrapping_floor()
     {
        let mut core =
            CompanionTrunkCore::with_session_nonce(200_000, DEFAULT_MAX_RTT_US, 500, 0xCAFE_1001);
        let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0xBEEF_2001);
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Before Hello or accepted Pong: no fresh accepted sync, begin_arm_request returns None.
        assert!(!core.has_fresh_accepted_sync(10_000));
        assert_eq!(core.begin_arm_request(10_000), None);

        // Deliver MCU Hello (last_arm_seq = None).
        let hello_w = ep.encode_hello(10_000, &mut mcu_buf).unwrap();
        let _ = core.ingest_rx_bytes(10_000, hello_w);
        assert!(!core.has_fresh_accepted_sync(10_000));
        assert_eq!(core.begin_arm_request(10_000), None);

        // 2. Dropped Pong without prior valid Pong A -> still unlocked -> begin_arm_request None.
        let p_drop = core.encode_ping(20_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(20_100, &p_drop);
        let _ = ep.encode_next_pong(20_120, &mut mcu_buf).unwrap().unwrap();
        // (Pong intentionally NOT delivered to companion.)
        assert!(!core.has_fresh_accepted_sync(25_000));
        assert_eq!(core.begin_arm_request(25_000), None);

        // 3. Excessive-RTT Pong (> 5_000 us) without prior valid Pong A -> rejected -> None.
        let p_rtt = core.encode_ping(30_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(30_100, &p_rtt);
        let pong_rtt = ep
            .encode_next_pong(30_120, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core.ingest_rx_bytes(36_000, &pong_rtt); // rtt = 5_980 > 5_000
        assert!(!core.has_fresh_accepted_sync(36_000));
        assert_eq!(core.begin_arm_request(36_000), None);

        // 4. Valid matched Pong A (ping_seq = 3, t3 = 100_120) locks ClockSync at t = 100_200.
        let p_a = core.encode_ping(100_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(100_100, &p_a);
        let pong_a = ep
            .encode_next_pong(100_120, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core.ingest_rx_bytes(100_200, &pong_a);
        assert!(core.has_fresh_accepted_sync(100_200));

        // Finding 3: Backdated pre-lock submission timestamp (100_199 < lock start 100_200) is
        // rejected even after first lock!
        assert_eq!(core.begin_arm_request(100_199), None);
        let intent_at_lock = core
            .begin_arm_request(100_200)
            .expect("exact lock start timestamp is valid");

        // 5. Lose Pong B 25 ms later AND reject Pong C for excessive RTT: Pong A stays valid and
        //    is NOT refreshed; original submission intent timestamp is preserved across queueing.
        let p_b = core.encode_ping(125_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(125_100, &p_b);
        let _ = ep.encode_next_pong(125_120, &mut mcu_buf).unwrap().unwrap(); // dropped

        let p_c = core.encode_ping(150_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(150_100, &p_c);
        let pong_c = ep
            .encode_next_pong(150_120, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core.ingest_rx_bytes(157_000, &pong_c); // rtt = 6_980 > 5_000

        // Queue intent at requested_at = 160_000, encode 40 ms later at now = 200_000.
        let intent_160 = core
            .begin_arm_request(160_000)
            .expect("valid Pong A still within 1 s");
        assert_eq!(intent_160.requested_at_companion_us(), 160_000);
        assert_eq!(
            intent_160.clock_lock_epoch(),
            intent_at_lock.clock_lock_epoch()
        );
        assert_eq!(
            intent_160.boot_session_epoch(),
            intent_at_lock.boot_session_epoch()
        );

        let expected_intent_mcu = core
            .clock_sync
            .companion_to_mcu_lower_bound_us(160_000)
            .unwrap();
        let encode_now_mcu = core
            .clock_sync
            .companion_to_mcu_lower_bound_us(200_000)
            .unwrap();
        assert!(expected_intent_mcu < encode_now_mcu);
        let arm_w = core
            .encode_arm_request(200_000, intent_160, &mut buf)
            .unwrap()
            .expect("valid Pong A still within 1 s")
            .to_vec();
        let CompanionFrame::ArmRequest(decoded_arm) = decode_companion_frame(&arm_w).unwrap()
        else {
            panic!("expected ArmRequest");
        };
        assert_eq!(decoded_arm.seq, 1);
        assert_eq!(decoded_arm.mcu_session_nonce, 0xBEEF_2001);
        assert_eq!(decoded_arm.timestamp_us, expected_intent_mcu);
        assert_eq!(decoded_arm.sync_ping_seq, 3);
        assert_eq!(decoded_arm.sync_t3_mcu_us, 100_120);
        assert!(ep.matches_recent_sent_pong(
            200_120,
            decoded_arm.sync_ping_seq,
            decoded_arm.sync_t3_mcu_us
        ));

        // Capture boundary intents while Pong A is still active, then keep RX alive at 300_000.
        // Aged queued intent (> 200_000 us skew-bounded: raw 199_981 -> scaled 200_001) is discarded.
        let intent_160_019 = core.begin_arm_request(160_019).unwrap();
        let tw_keepalive = ep
            .encode_telemetry(
                sample_mcu_telemetry(300_000, ControlAuthority::McuFailsafe, 0, 0),
                &mut mcu_buf,
            )
            .unwrap()
            .to_vec();
        let _ = core.ingest_rx_bytes(300_000, &tw_keepalive);
        assert!(core.has_fresh_accepted_sync(360_000));
        assert_eq!(
            core.encode_arm_request(360_000, intent_160_019, &mut buf),
            Ok(None)
        );

        // Exact inclusive boundary (raw 199_980 -> scaled 200_000) is still accepted.
        let intent_160_020 = core.begin_arm_request(160_020).unwrap();
        let exact_boundary_w = core
            .encode_arm_request(360_000, intent_160_020, &mut buf)
            .unwrap()
            .expect("exact 200_000 us skew-bounded intent age must be accepted")
            .to_vec();
        let CompanionFrame::ArmRequest(exact_arm) =
            decode_companion_frame(&exact_boundary_w).unwrap()
        else {
            panic!("expected ArmRequest");
        };
        assert_eq!(exact_arm.seq, 2);

        // Two intents begun on the same core before any encode: the older one still encodes one
        // frame carrying the literal next sequence (no active-intent slot race), and each intent
        // is consumed by value once.
        let earlier_intent = core.begin_arm_request(360_000).unwrap();
        let later_intent = core.begin_arm_request(360_000).unwrap();
        assert!(core.is_arm_intent_valid(360_000, &earlier_intent));
        assert!(core.is_arm_intent_valid(360_000, &later_intent));
        let earlier_wire = core
            .encode_arm_request(360_000, earlier_intent, &mut buf)
            .unwrap()
            .expect("earlier intent on same core must encode")
            .to_vec();
        let CompanionFrame::ArmRequest(earlier_arm) =
            decode_companion_frame(&earlier_wire).unwrap()
        else {
            panic!("expected ArmRequest");
        };
        assert_eq!(earlier_arm.seq, 3);
        drop(later_intent);

        // Future submission timestamp (> now) is discarded.
        let intent_360_001 = core.begin_arm_request(360_001).unwrap();
        assert_eq!(
            core.encode_arm_request(360_000, intent_360_001, &mut buf),
            Ok(None)
        );

        // Later valid Pong D within the SAME continuous lock allows encoding an intent captured
        // earlier in that same lock!
        let intent_before_d = core.begin_arm_request(360_000).unwrap();
        let p_d = core.encode_ping(370_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(370_100, &p_d);
        let pong_d = ep
            .encode_next_pong(370_120, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core.ingest_rx_bytes(370_200, &pong_d);
        let arm_after_d = core
            .encode_arm_request(380_000, intent_before_d, &mut buf)
            .unwrap()
            .expect("later Pong in same continuous lock preserves earlier intent")
            .to_vec();
        let CompanionFrame::ArmRequest(decoded_after_d) =
            decode_companion_frame(&arm_after_d).unwrap()
        else {
            panic!("expected ArmRequest");
        };
        assert_eq!(decoded_after_d.seq, 4);
        assert_eq!(decoded_after_d.sync_t3_mcu_us, 370_120);

        // 6. Keep transport RX alive via telemetry past Pong D + 1_000_000 us (t4 = 370_200 -> 1_370_201):
        //    Capture a valid epoch-1 intent at 1_360_000 (just before Pong D expires), then let
        //    Pong D expire at 1_380_000 and re-lock into epoch 2 at 1_390_200: the epoch-1 intent
        //    is only 30.3 ms old at 1_390_300 yet MUST stay rejected due to lock-epoch loss!
        for k in 1..=6u64 {
            let t = 400_000 + k * 160_000;
            let tw = ep
                .encode_telemetry(
                    sample_mcu_telemetry(t, ControlAuthority::McuFailsafe, 0, 0),
                    &mut mcu_buf,
                )
                .unwrap()
                .to_vec();
            let _ = core.ingest_rx_bytes(t, &tw);
        }
        let pre_relock_intent = core.begin_arm_request(1_360_000).unwrap();
        let tw_exp = ep
            .encode_telemetry(
                sample_mcu_telemetry(1_380_000, ControlAuthority::McuFailsafe, 0, 0),
                &mut mcu_buf,
            )
            .unwrap()
            .to_vec();
        let _ = core.ingest_rx_bytes(1_380_000, &tw_exp);
        assert!(!core.has_fresh_accepted_sync(1_380_000));
        assert_eq!(core.begin_arm_request(1_380_000), None);
        assert!(!core.is_arm_intent_valid(1_380_000, &pre_relock_intent));
        // Re-lock into epoch 2 at 1_390_200: pre-relock intent (epoch 1) and backdated timestamp
        // (1_390_199) remain rejected, while a fresh epoch-2 intent succeeds!
        let p_e = core.encode_ping(1_390_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(1_390_100, &p_e);
        let pong_e = ep
            .encode_next_pong(1_390_120, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core.ingest_rx_bytes(1_390_200, &pong_e);
        assert!(!core.is_arm_intent_valid(1_390_300, &pre_relock_intent));
        assert_eq!(
            core.encode_arm_request(1_390_300, pre_relock_intent, &mut buf),
            Ok(None),
            "pre-relock intent from prior lock epoch must never revive after re-lock"
        );
        assert_eq!(core.begin_arm_request(1_390_199), None);
        let fresh_epoch2 = core.begin_arm_request(1_390_200).unwrap();
        assert!(
            core.encode_arm_request(1_390_300, fresh_epoch2, &mut buf)
                .unwrap()
                .is_some()
        );

        // 7. Companion restart recovery at MCU floor 16 and wrap at u32::MAX using seq_is_newer:
        //    Advance MCU endpoint to seq 16.
        let arm_16 = ArmRequestFrame {
            seq: 16,
            mcu_session_nonce: 0xBEEF_2001,
            timestamp_us: 1_500_000,
            sync_ping_seq: 3,
            sync_t3_mcu_us: 100_120,
        };
        let _ = ep.ingest_rx_bytes(
            1_500_000,
            encode_companion_frame(&CompanionFrame::ArmRequest(arm_16), &mut buf).unwrap(),
        );
        assert_eq!(ep.last_arm_seq(), Some(16));

        // Restarted companion starts fresh (next_arm_seq = None), exchanges Hello & Ping/Pong.
        let mut restarted =
            CompanionTrunkCore::with_session_nonce(200_000, DEFAULT_MAX_RTT_US, 500, 0xCAFE_2002);
        let ch = restarted
            .encode_hello(1_510_000, &mut buf)
            .unwrap()
            .to_vec();
        let _ = ep.ingest_rx_bytes(1_510_000, &ch);
        let mh_16 = ep.encode_hello(1_510_100, &mut mcu_buf).unwrap().to_vec();
        let _ = restarted.ingest_rx_bytes(1_510_200, &mh_16);
        let rp = restarted.encode_ping(1_511_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(1_511_050, &rp);
        let rpong = ep
            .encode_next_pong(1_511_080, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = restarted.ingest_rx_bytes(1_511_150, &rpong);

        let ri_17 = restarted.begin_arm_request(1_512_000).unwrap();
        let arm_17_w = restarted
            .encode_arm_request(1_512_000, ri_17, &mut buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let CompanionFrame::ArmRequest(a17) = decode_companion_frame(&arm_17_w).unwrap() else {
            panic!("expected ArmRequest");
        };
        assert_eq!(a17.seq, 17);
        // Delayed periodic Hello still advertising Some(16) must NOT roll back next_arm_seq from 17!
        let _ = restarted.ingest_rx_bytes(1_512_100, &mh_16);
        let ri_18 = restarted.begin_arm_request(1_512_200).unwrap();
        let arm_18_w = restarted
            .encode_arm_request(1_512_200, ri_18, &mut buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let CompanionFrame::ArmRequest(a18) = decode_companion_frame(&arm_18_w).unwrap() else {
            panic!("expected ArmRequest");
        };
        assert_eq!(a18.seq, 18);

        // Floor u32::MAX -> restarted companion sends 0 on first attempt, then fresh 1 on next.
        for target_seq in [0x8000_0000u32, u32::MAX] {
            let _ = ep.ingest_rx_bytes(
                1_520_000,
                encode_companion_frame(
                    &CompanionFrame::ArmRequest(ArmRequestFrame {
                        seq: target_seq,
                        ..arm_16
                    }),
                    &mut buf,
                )
                .unwrap(),
            );
        }
        assert_eq!(ep.last_arm_seq(), Some(u32::MAX));

        let mut wrap_comp =
            CompanionTrunkCore::with_session_nonce(200_000, DEFAULT_MAX_RTT_US, 500, 0xCAFE_3003);
        let ch2 = wrap_comp
            .encode_hello(1_530_000, &mut buf)
            .unwrap()
            .to_vec();
        let _ = ep.ingest_rx_bytes(1_530_000, &ch2);
        let mh_max = ep.encode_hello(1_530_100, &mut mcu_buf).unwrap().to_vec();
        let _ = wrap_comp.ingest_rx_bytes(1_530_200, &mh_max);
        let wp = wrap_comp.encode_ping(1_531_000, &mut buf).unwrap().to_vec();
        let _ = ep.ingest_rx_bytes(1_531_050, &wp);
        let wpong = ep
            .encode_next_pong(1_531_080, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = wrap_comp.ingest_rx_bytes(1_531_150, &wpong);

        let wi_0 = wrap_comp.begin_arm_request(1_532_000).unwrap();
        let a0_w = wrap_comp
            .encode_arm_request(1_532_000, wi_0, &mut buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let s0 = ep.ingest_rx_bytes(1_532_100, &a0_w);
        assert_eq!(s0.latest_arm_request.map(|(_, r)| r.seq), Some(0));
        // Duplicate 0 and prior MAX rejected.
        assert_eq!(
            ep.ingest_rx_bytes(1_532_200, &a0_w).latest_arm_request,
            None
        );
        assert_eq!(
            ep.ingest_rx_bytes(
                1_532_250,
                encode_companion_frame(
                    &CompanionFrame::ArmRequest(ArmRequestFrame {
                        seq: u32::MAX,
                        ..arm_16
                    }),
                    &mut buf,
                )
                .unwrap(),
            )
            .latest_arm_request,
            None
        );
        // Fresh 1 accepted subject to all gates.
        let wi_1 = wrap_comp.begin_arm_request(1_533_000).unwrap();
        let a1_w = wrap_comp
            .encode_arm_request(1_533_000, wi_1, &mut buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let s1 = ep.ingest_rx_bytes(1_533_100, &a1_w);
        assert_eq!(s1.latest_arm_request.map(|(_, r)| r.seq), Some(1));

        // Closing the transport stream immediately fails closed on both sync check and arm encode,
        // even while ClockSync and last_accepted_pong were otherwise fresh.
        let wi_closed = wrap_comp.begin_arm_request(1_533_100).unwrap();
        assert!(wrap_comp.has_fresh_accepted_sync(1_533_100));
        wrap_comp.note_stream_closed();
        assert!(!wrap_comp.has_fresh_accepted_sync(1_533_100));
        assert_eq!(wrap_comp.begin_arm_request(1_533_100), None);
        assert_eq!(
            wrap_comp.encode_arm_request(1_533_100, wi_closed, &mut buf),
            Ok(None)
        );
    }

    // spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
    #[tokio::test]
    async fn async_trunk_handle_request_network_arm_discards_unlocked_and_wrong_epoch_and_sends_once()
     {
        let (comp_side, mcu_side) = tokio::io::duplex(4096);
        let (comp_rx, comp_tx) = tokio::io::split(comp_side);
        let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);

        let handle = spawn_companion_trunk_io(comp_rx, comp_tx, TrunkConfig::default()).unwrap();

        // 1. Before lock: request_network_arm returns false and does NOT queue a deferred arm.
        assert!(!handle.request_network_arm());

        let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x7777_0001);
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut rx_buf = [0u8; 256];
        let hello = ep.encode_hello(100_000, &mut mcu_buf).unwrap().to_vec();
        mcu_tx.write_all(&hello).await.unwrap();

        let mut locked = false;
        let mut saw_arm_while_locking = false;
        for iter in 0..30u64 {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(50), mcu_rx.read(&mut rx_buf)).await
                && n > 0
            {
                let mcu_t = 100_000 + iter * 5_000;
                let step = ep.ingest_rx_bytes(mcu_t, &rx_buf[..n]);
                if step.latest_arm_request.is_some() {
                    saw_arm_while_locking = true;
                }
                while let Ok(Some(pong)) = ep.encode_next_pong(mcu_t + 50, &mut mcu_buf) {
                    mcu_tx.write_all(pong).await.unwrap();
                }
            }
            if handle.latest_health().clock_locked {
                locked = true;
                break;
            }
        }
        assert!(locked);
        assert!(
            !saw_arm_while_locking,
            "unlocked request_network_arm must never fire after later clock lock"
        );

        // 2. Wrong boot_session_epoch returns false immediately.
        let obs = handle.observe_state();
        assert!(!handle.request_network_arm_for_boot(obs.boot_session_epoch.wrapping_add(1)));

        // 3. Matching boot_session_epoch emits exactly ONE ArmRequestFrame.
        assert!(handle.request_network_arm_for_boot(obs.boot_session_epoch));
        let mut arm_frames = Vec::new();
        for iter in 0..10u64 {
            if let Ok(Ok(n)) =
                tokio::time::timeout(Duration::from_millis(40), mcu_rx.read(&mut rx_buf)).await
                && n > 0
            {
                let mcu_t = 250_000 + iter * 5_000;
                let step = ep.ingest_rx_bytes(mcu_t, &rx_buf[..n]);
                if let Some((_, req)) = step.latest_arm_request {
                    arm_frames.push(req);
                }
                while let Ok(Some(pong)) = ep.encode_next_pong(mcu_t + 50, &mut mcu_buf) {
                    mcu_tx.write_all(pong).await.unwrap();
                }
            }
        }
        assert_eq!(
            arm_frames.len(),
            1,
            "one-shot ArmRequest must emit exactly once"
        );
        assert_eq!(arm_frames[0].seq, 1);
        assert_eq!(arm_frames[0].mcu_session_nonce, 0x7777_0001);
        assert!(ep.matches_recent_sent_pong(
            300_000,
            arm_frames[0].sync_ping_seq,
            arm_frames[0].sync_t3_mcu_us
        ));

        // 4. Loss of submitting clock_lock_epoch discards a queued arm request before encode,
        //    and a reboot (new MCU session_nonce) rejects stale boot_session_epoch.
        let epoch_before_reboot = handle.observe_state().boot_session_epoch;
        ep.reseed_session_nonce(0x7777_0002);
        let new_hello = ep.encode_hello(400_000, &mut mcu_buf).unwrap().to_vec();
        mcu_tx.write_all(&new_hello).await.unwrap();
        for _ in 0..10 {
            tokio::time::sleep(Duration::from_millis(5)).await;
            if handle.observe_state().boot_session_epoch != epoch_before_reboot {
                break;
            }
        }
        assert_ne!(
            handle.observe_state().boot_session_epoch,
            epoch_before_reboot
        );
        // Pre-reboot boot_session_epoch is rejected immediately and never fires after re-lock.
        assert!(!handle.request_network_arm_for_boot(epoch_before_reboot));

        let _ = handle.shutdown().await;
    }

    // spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
    #[tokio::test(start_paused = true)]
    async fn pending_arm_request_discarded_on_lock_epoch_loss_and_abandoned_on_mid_write_reboot() {
        use bbwire::CompanionFrameDecoder;
        use std::collections::VecDeque;
        use std::task::Waker;

        struct GateState {
            blocked: bool,
            allow_bytes: Option<usize>,
            written: VecDeque<u8>,
            waker: Option<Waker>,
        }
        struct GatedTx(Arc<Mutex<GateState>>);
        impl AsyncWrite for GatedTx {
            fn poll_write(
                self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                let mut st = self.0.lock().unwrap();
                if st.blocked {
                    st.waker = Some(cx.waker().clone());
                    return Poll::Pending;
                }
                if let Some(rem) = st.allow_bytes {
                    if rem == 0 {
                        st.waker = Some(cx.waker().clone());
                        return Poll::Pending;
                    }
                    let take = rem.min(buf.len());
                    st.written.extend(&buf[..take]);
                    st.allow_bytes = Some(rem - take);
                    return Poll::Ready(Ok(take));
                }
                st.written.extend(buf);
                Poll::Ready(Ok(buf.len()))
            }
            fn poll_flush(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
            fn poll_shutdown(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
        }

        let (comp_rx, mut mcu_tx) = tokio::io::duplex(4096);
        let gate = Arc::new(Mutex::new(GateState {
            blocked: false,
            allow_bytes: None,
            written: VecDeque::new(),
            waker: None,
        }));
        let handle = spawn_companion_trunk_io(
            comp_rx,
            GatedTx(Arc::clone(&gate)),
            TrunkConfig {
                write_timeout_us: 2_000_000,
                ..TrunkConfig::default()
            },
        )
        .unwrap();

        let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x8888_0001);
        let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut t_mcu = 100_000u64;

        let drain_raw_and_reply = |gate: &Arc<Mutex<GateState>>,
                                   raw_dec: &mut CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
                                   ep: &mut McuTrunkEndpoint<4>,
                                   t_mcu: &mut u64,
                                   mcu_buf: &mut [u8; MAX_WIRE_FRAME_LEN]|
         -> (Vec<u8>, Vec<ArmRequestFrame>, Vec<u8>) {
            let bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
            let mut raw_arms = Vec::new();
            let mut replies = Vec::new();
            if !bytes.is_empty() {
                for &b in &bytes {
                    if let Some(Ok(CompanionFrame::ArmRequest(req))) = raw_dec.push_byte(b) {
                        raw_arms.push(req);
                    }
                }
                *t_mcu += 1_000;
                let _ = ep.ingest_rx_bytes(*t_mcu, &bytes);
                while let Ok(Some(pong)) = ep.encode_next_pong(*t_mcu + 50, mcu_buf) {
                    replies.extend_from_slice(pong);
                }
            }
            (bytes, raw_arms, replies)
        };

        // 1. Establish initial Hello + ClockSync lock on boot 1 (0x8888_0001).
        mcu_tx
            .write_all(ep.encode_hello(t_mcu, &mut mcu_buf).unwrap())
            .await
            .unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }
        for _ in 0..40 {
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            let (_, _, replies) =
                drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
            if !replies.is_empty() {
                tokio::time::advance(Duration::from_micros(200)).await;
                mcu_tx.write_all(&replies).await.unwrap();
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
            }
            if handle.latest_health().clock_locked {
                break;
            }
        }
        assert!(handle.latest_health().clock_locked);
        let boot_epoch_1 = handle.observe_state().boot_session_epoch;

        // 2. Finding 4a: Ordinary `request_network_arm()` blocked BEFORE byte 0 across MCU reboot
        //    (Hello 0x8888_0001 -> 0x8888_0002) must emit ZERO raw ArmRequest bytes on the wire!
        let _ = drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
        gate.lock().unwrap().blocked = true;
        assert!(handle.request_network_arm());
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }
        tokio::time::advance(Duration::from_millis(2)).await;
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }

        ep.reseed_session_nonce(0x8888_0002);
        mcu_tx
            .write_all(ep.encode_hello(50_000, &mut mcu_buf).unwrap())
            .await
            .unwrap();
        for _ in 0..10 {
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            if handle.observe_state().boot_session_epoch != boot_epoch_1 {
                break;
            }
            tokio::time::advance(Duration::from_millis(2)).await;
        }
        assert_ne!(handle.observe_state().boot_session_epoch, boot_epoch_1);

        {
            let mut st = gate.lock().unwrap();
            st.blocked = false;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        t_mcu = 60_000;
        let mut raw_pre_reboot_arms = Vec::new();
        for _ in 0..40 {
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            let (_, arms, replies) =
                drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
            raw_pre_reboot_arms.extend(arms);
            if !replies.is_empty() {
                tokio::time::advance(Duration::from_micros(200)).await;
                mcu_tx.write_all(&replies).await.unwrap();
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
            }
            if handle.latest_health().clock_locked {
                break;
            }
        }
        assert!(
            raw_pre_reboot_arms.is_empty(),
            "ordinary request_network_arm() must emit zero raw ArmRequest frames after reboot: {raw_pre_reboot_arms:?}"
        );
        assert!(handle.latest_health().clock_locked);

        // 3. Finding 4b: Unchanged Hello every 80 ms + 242 ms TX stall under 2 s write_timeout:
        //    BOTH `request_network_arm()` and `request_network_arm_for_boot(boot)` must abort
        //    at the 200 ms intent deadline and emit ZERO raw ArmRequest frames on release!
        for use_boot_api in [false, true] {
            let boot_now = handle.observe_state().boot_session_epoch;
            let _ = drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
            gate.lock().unwrap().blocked = true;
            if use_boot_api {
                assert!(handle.request_network_arm_for_boot(boot_now));
            } else {
                assert!(handle.request_network_arm());
            }
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            // Keep RX alive with unchanged Hello every 80 ms across a 242 ms stall (< 2 s write_timeout).
            for step_ms in [80u64, 80, 82] {
                tokio::time::advance(Duration::from_millis(step_ms)).await;
                t_mcu += step_ms * 1_000;
                let hw = ep.encode_hello(t_mcu, &mut mcu_buf).unwrap().to_vec();
                mcu_tx.write_all(&hw).await.unwrap();
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
            }
            {
                let mut st = gate.lock().unwrap();
                st.blocked = false;
                if let Some(w) = st.waker.take() {
                    w.wake();
                }
            }
            let mut raw_expired_arms = Vec::new();
            for _ in 0..15 {
                tokio::time::advance(Duration::from_millis(2)).await;
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
                let (_, arms, replies) =
                    drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
                raw_expired_arms.extend(arms);
                if !replies.is_empty() {
                    tokio::time::advance(Duration::from_micros(200)).await;
                    mcu_tx.write_all(&replies).await.unwrap();
                    for _ in 0..5 {
                        tokio::task::yield_now().await;
                    }
                }
            }
            assert!(
                raw_expired_arms.is_empty(),
                "stalled 242 ms arm request (use_boot_api={use_boot_api}) must emit zero raw ArmRequest frames: {raw_expired_arms:?}"
            );
            assert!(handle.latest_health().clock_locked);
        }

        // 4. Finding 4c: Partial write (first 6 bytes accepted, then stalled across 242 ms with
        //    unchanged Hello every 80 ms) must abandon remaining bytes (zero complete raw
        //    ArmRequest frames), emit a leading 0x00 COBS resync delimiter before the next frame,
        //    and keep the trunk running cleanly!
        let _ = drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
        {
            let mut st = gate.lock().unwrap();
            st.blocked = false;
            st.allow_bytes = Some(6);
        }
        assert!(handle.request_network_arm());
        for _ in 0..10 {
            tokio::task::yield_now().await;
        }
        let partial_bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
        assert_eq!(
            partial_bytes.len(),
            6,
            "expected exact 6-byte partial write"
        );
        assert!(
            !partial_bytes.contains(&0x00),
            "6-byte COBS prefix cannot terminate an ArmRequest frame"
        );
        for &b in &partial_bytes {
            assert!(raw_dec.push_byte(b).is_none());
        }
        for step_ms in [80u64, 80, 82] {
            tokio::time::advance(Duration::from_millis(step_ms)).await;
            t_mcu += step_ms * 1_000;
            let hw = ep.encode_hello(t_mcu, &mut mcu_buf).unwrap().to_vec();
            mcu_tx.write_all(&hw).await.unwrap();
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
        }
        // Release TX: next emitted bytes must start with COBS_ABORT_RESYNC (256x 0xFF + 0x00),
        // zero complete ArmRequest frames may decode, and subsequent Ping/Pong traffic stays healthy!
        {
            let mut st = gate.lock().unwrap();
            st.allow_bytes = None;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        let mut post_abort_bytes = Vec::new();
        let mut raw_partial_arms = Vec::new();
        for _ in 0..25 {
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            let (bytes, arms, replies) =
                drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
            post_abort_bytes.extend_from_slice(&bytes);
            raw_partial_arms.extend(arms);
            if !replies.is_empty() {
                tokio::time::advance(Duration::from_micros(200)).await;
                mcu_tx.write_all(&replies).await.unwrap();
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
            }
        }
        assert!(
            post_abort_bytes.starts_with(&COBS_ABORT_RESYNC),
            "partial arm abort must prepend COBS_ABORT_RESYNC overflow padding + 0x00"
        );
        assert!(
            raw_partial_arms.is_empty(),
            "partial arm abort must never finish an expired ArmRequest frame: {raw_partial_arms:?}"
        );

        // 5. Stall writer on an outbound Ping first, then submit request_network_arm while locked
        //    at epoch L; advance > 1 s with telemetry-only RX (no Pongs -> lock lapses), unblock
        //    TX, and re-lock at epoch L+1: pre-loss queued intent must be discarded (0 raw frames)!
        gate.lock().unwrap().blocked = true;
        tokio::time::advance(Duration::from_millis(26)).await;
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }
        assert!(handle.request_network_arm());
        for _ in 1..=12u64 {
            tokio::time::advance(Duration::from_millis(100)).await;
            t_mcu += 100_000;
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            let tw = ep
                .encode_telemetry(
                    sample_mcu_telemetry(t_mcu, ControlAuthority::McuFailsafe, 0, 0),
                    &mut mcu_buf,
                )
                .unwrap()
                .to_vec();
            mcu_tx.write_all(&tw).await.unwrap();
        }
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }
        assert!(!handle.latest_health().clock_locked);
        {
            let mut st = gate.lock().unwrap();
            st.blocked = false;
            if let Some(w) = st.waker.take() {
                w.wake();
            }
        }
        let mut raw_post_lock_loss_arms = Vec::new();
        for _ in 0..40 {
            tokio::time::advance(Duration::from_millis(2)).await;
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            let (_, arms, replies) =
                drain_raw_and_reply(&gate, &mut raw_dec, &mut ep, &mut t_mcu, &mut mcu_buf);
            raw_post_lock_loss_arms.extend(arms);
            if !replies.is_empty() {
                tokio::time::advance(Duration::from_micros(200)).await;
                mcu_tx.write_all(&replies).await.unwrap();
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
            }
            if handle.latest_health().clock_locked {
                break;
            }
        }
        assert!(handle.latest_health().clock_locked);
        assert!(
            raw_post_lock_loss_arms.is_empty(),
            "intent queued before lock-epoch loss must emit zero raw ArmRequest frames after re-lock: {raw_post_lock_loss_arms:?}"
        );

        let _ = handle.shutdown().await;

        // 6. Verify `write_frame_bounded_guarded` proactively aborts a permanently stalled arm
        //    write at the 200 ms intent deadline (well before 2 s write_timeout) while unchanged
        //    Hello frames keep transport RX alive!
        let boot = Instant::now();
        let core_dl = Arc::new(Mutex::new(CompanionTrunkCore::with_session_nonce(
            200_000,
            DEFAULT_MAX_RTT_US,
            500,
            0xCAFE_4004,
        )));
        let mut ep_dl = McuTrunkEndpoint::<4>::with_session_nonce(0x8888_0004);
        let mut dl_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut dl_mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let h_dl = ep_dl.encode_hello(1_000, &mut dl_mcu_buf).unwrap().to_vec();
        core_dl.lock().unwrap().ingest_rx_bytes(0, &h_dl);
        let p_dl = core_dl
            .lock()
            .unwrap()
            .encode_ping(0, &mut dl_buf)
            .unwrap()
            .to_vec();
        let _ = ep_dl.ingest_rx_bytes(1_050, &p_dl);
        let pong_dl = ep_dl
            .encode_next_pong(1_080, &mut dl_mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        tokio::time::advance(Duration::from_micros(200)).await;
        core_dl.lock().unwrap().ingest_rx_bytes(200, &pong_dl);
        let intent_dl = core_dl.lock().unwrap().begin_arm_request(200).unwrap();
        let guard_dl = intent_dl.write_guard();
        assert_eq!(
            core_dl
                .lock()
                .unwrap()
                .arm_write_guard_deadline_us(guard_dl),
            Some(200 + ARM_INTENT_MAX_COMPANION_AGE_US + 1)
        );
        let arm_dl_wire = core_dl
            .lock()
            .unwrap()
            .encode_arm_request(200, intent_dl, &mut dl_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let stall_gate = Arc::new(Mutex::new(GateState {
            blocked: true,
            allow_bytes: None,
            written: VecDeque::new(),
            waker: None,
        }));
        let (purge_tx_dl, mut purge_rx_dl) = watch::channel(0u64);
        let (_stop_tx_dl, mut stop_rx_dl) = watch::channel(false);
        let core_dl_clone = Arc::clone(&core_dl);
        let stall_gate_clone = Arc::clone(&stall_gate);
        let write_task = tokio::spawn(async move {
            let mut w = GatedTx(stall_gate_clone);
            let mut need_resync = false;
            let outcome = write_frame_bounded_guarded(
                &mut w,
                &arm_dl_wire,
                Duration::from_secs(2),
                boot,
                &core_dl_clone,
                &mut purge_rx_dl,
                &mut stop_rx_dl,
                &mut need_resync,
                Some(guard_dl.boot_session_epoch),
                Some(guard_dl),
            )
            .await;
            (outcome, need_resync)
        });
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }
        assert!(!write_task.is_finished());
        for step_ms in [80u64, 80] {
            tokio::time::advance(Duration::from_millis(step_ms)).await;
            let now_dl = elapsed_us(boot);
            let h_keep = ep_dl
                .encode_hello(1_000 + now_dl, &mut dl_mcu_buf)
                .unwrap()
                .to_vec();
            core_dl.lock().unwrap().ingest_rx_bytes(now_dl, &h_keep);
            purge_tx_dl.send_modify(|v| *v = v.wrapping_add(1));
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
        }
        assert!(!write_task.is_finished());
        // Advance past the 200 ms intent deadline WITHOUT sending a purge wakeup (stale_dl is at
        // 360 ms): only `arm_intent_deadline_us` can wake and abort the stalled write at 202 ms!
        tokio::time::advance(Duration::from_millis(42)).await;
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }
        assert!(
            write_task.is_finished(),
            "stalled arm write must abort proactively at 200 ms intent deadline without waiting for 2 s timeout"
        );
        let (dl_outcome, dl_resync) = write_task.await.unwrap();
        assert_eq!(dl_outcome, WriteOutcome::ArmGuardInvalidated);
        assert!(!dl_resync);
        assert!(stall_gate.lock().unwrap().written.is_empty());
    }

    // spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
    #[test]
    fn arm_request_intent_binds_to_originating_core_and_consumes_once() {
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // Core A locks on MCU nonce 8888 at 500_200 -> epochs (1, 1) -> captures intent_a at 510_000,
        // then closes A.
        let mut core_a =
            CompanionTrunkCore::with_session_nonce(200_000, DEFAULT_MAX_RTT_US, 500, 0xCAFE_A001);
        let mut ep_a = McuTrunkEndpoint::<4>::with_session_nonce(8888);
        let ha = ep_a.encode_hello(500_000, &mut mcu_buf).unwrap().to_vec();
        let _ = core_a.ingest_rx_bytes(500_000, &ha);
        let pa = core_a.encode_ping(500_100, &mut buf).unwrap().to_vec();
        let _ = ep_a.ingest_rx_bytes(500_140, &pa);
        let ponga = ep_a
            .encode_next_pong(500_160, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core_a.ingest_rx_bytes(500_200, &ponga);
        let intent_a1 = core_a
            .begin_arm_request(510_000)
            .expect("core A locked at (1, 1)");
        assert_eq!(intent_a1.clock_lock_epoch(), 1);
        assert_eq!(intent_a1.boot_session_epoch(), 1);
        core_a.note_stream_closed();

        // Core B locks on MCU nonce 1 at 515_200 -> ALSO reaches epochs (1, 1).
        let mut core_b =
            CompanionTrunkCore::with_session_nonce(200_000, DEFAULT_MAX_RTT_US, 500, 0xCAFE_B001);
        let mut ep_b = McuTrunkEndpoint::<4>::with_session_nonce(1);
        let hb = ep_b.encode_hello(515_000, &mut mcu_buf).unwrap().to_vec();
        let _ = core_b.ingest_rx_bytes(515_000, &hb);
        let pb = core_b.encode_ping(515_100, &mut buf).unwrap().to_vec();
        let _ = ep_b.ingest_rx_bytes(515_140, &pb);
        let pongb = ep_b
            .encode_next_pong(515_160, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core_b.ingest_rx_bytes(515_200, &pongb);

        // Before B has created any intent, B MUST reject A's intent even though epochs match (1, 1).
        assert!(!core_b.is_arm_intent_valid(519_400, &intent_a1));
        assert_eq!(
            core_b.encode_arm_request(519_400, intent_a1, &mut buf),
            Ok(None),
            "intent from core A must never encode on core B even with equal (1, 1) epochs"
        );

        // Even when a fresh core C ALSO reaches (1, 1) and B ALSO begins its own intents,
        // C's intent is still rejected on B by core_instance_id!
        let mut core_c =
            CompanionTrunkCore::with_session_nonce(200_000, DEFAULT_MAX_RTT_US, 500, 0xCAFE_C001);
        let mut ep_c = McuTrunkEndpoint::<4>::with_session_nonce(9999);
        let hc = ep_c.encode_hello(515_000, &mut mcu_buf).unwrap().to_vec();
        let _ = core_c.ingest_rx_bytes(515_000, &hc);
        let pc = core_c.encode_ping(515_100, &mut buf).unwrap().to_vec();
        let _ = ep_c.ingest_rx_bytes(515_140, &pc);
        let pongc = ep_c
            .encode_next_pong(515_160, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core_c.ingest_rx_bytes(515_200, &pongc);
        let intent_c = core_c.begin_arm_request(519_000).unwrap();
        let intent_b1 = core_b.begin_arm_request(519_100).unwrap();
        let intent_b2 = core_b.begin_arm_request(519_200).unwrap();
        assert_eq!(intent_c.clock_lock_epoch(), intent_b1.clock_lock_epoch());
        assert_eq!(
            intent_c.boot_session_epoch(),
            intent_b1.boot_session_epoch()
        );
        assert!(!core_b.is_arm_intent_valid(519_400, &intent_c));
        assert_eq!(
            core_b.encode_arm_request(519_400, intent_c, &mut buf),
            Ok(None),
            "foreign core intent must be rejected even when target core has equal (1, 1) epochs"
        );
        // Core B's earlier intent_b1 remains valid even though intent_b2 was begun before any
        // encode, and survives a newer Pong in the same continuous lock (continuous-lock
        // newer-Pong control).
        let pb2 = core_b.encode_ping(519_300, &mut buf).unwrap().to_vec();
        let _ = ep_b.ingest_rx_bytes(519_340, &pb2);
        let pongb2 = ep_b
            .encode_next_pong(519_360, &mut mcu_buf)
            .unwrap()
            .unwrap()
            .to_vec();
        let _ = core_b.ingest_rx_bytes(519_400, &pongb2);
        assert!(core_b.is_arm_intent_valid(519_500, &intent_b1));
        let wire_b = core_b
            .encode_arm_request(519_500, intent_b1, &mut buf)
            .unwrap()
            .expect(
                "earlier own intent encodes once and survives newer Pong in same continuous lock",
            )
            .to_vec();
        let CompanionFrame::ArmRequest(decoded_b) = decode_companion_frame(&wire_b).unwrap() else {
            panic!("expected ArmRequest");
        };
        assert_eq!(decoded_b.seq, 1);
        assert_eq!(decoded_b.mcu_session_nonce, 1);
        assert_eq!(decoded_b.sync_t3_mcu_us, 519_360);
        drop(intent_b2);
    }

    // spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
    #[tokio::test(start_paused = true)]
    async fn concurrent_and_competing_handle_arm_submissions_emit_one_frame_and_ignore_wrong_boot()
    {
        use bbwire::CompanionFrameDecoder;
        use std::collections::VecDeque;
        use std::sync::Barrier;

        struct CaptureTx(Arc<Mutex<VecDeque<u8>>>);

        impl AsyncWrite for CaptureTx {
            fn poll_write(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                self.0.lock().unwrap().extend(buf);
                Poll::Ready(Ok(buf.len()))
            }

            fn poll_flush(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }

            fn poll_shutdown(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
        }

        let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
        let captured = Arc::new(Mutex::new(VecDeque::<u8>::new()));
        let handle = spawn_companion_trunk_io(
            comp_rx,
            CaptureTx(Arc::clone(&captured)),
            TrunkConfig::default(),
        )
        .unwrap();

        let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x4444_0001);
        let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut t_mcu = 100_000u64;

        let hw = ep.encode_hello(t_mcu, &mut mcu_buf).unwrap().to_vec();
        mcu_tx.write_all(&hw).await.unwrap();
        for _ in 0..5 {
            tokio::task::yield_now().await;
        }
        for _ in 0..40 {
            tokio::time::advance(Duration::from_millis(2)).await;
            t_mcu += 2_000;
            for _ in 0..5 {
                tokio::task::yield_now().await;
            }
            let bytes: Vec<u8> = captured.lock().unwrap().drain(..).collect();
            let _ = ep.ingest_rx_bytes(t_mcu, &bytes);
            let mut pongs = Vec::new();
            while ep.has_pending_pong() {
                pongs.extend_from_slice(
                    ep.encode_next_pong(t_mcu + 20, &mut mcu_buf)
                        .unwrap()
                        .unwrap(),
                );
            }
            if !pongs.is_empty() {
                tokio::time::advance(Duration::from_micros(200)).await;
                t_mcu += 200;
                mcu_tx.write_all(&pongs).await.unwrap();
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
            }
            if handle.latest_health().clock_locked {
                break;
            }
        }
        assert!(handle.latest_health().clock_locked);
        let epoch = handle.observe_state().boot_session_epoch;
        let cmd1 = handle.command_handle();
        let cmd2 = handle.command_handle();

        // 1. Two competing submissions before the writer drains + a wrong-boot submission:
        //    both valid calls return true, the wrong-boot call returns false without displacing
        //    the pending request, and draining emits exactly 1 valid raw ArmRequest frame (seq 1).
        captured.lock().unwrap().clear();
        assert!(cmd1.request_network_arm());
        assert!(cmd2.request_network_arm_for_boot(epoch));
        assert!(!cmd1.request_network_arm_for_boot(epoch.wrapping_add(1)));
        for _ in 0..10 {
            tokio::task::yield_now().await;
        }
        let drain1: Vec<u8> = captured.lock().unwrap().drain(..).collect();
        let mut arms1 = Vec::new();
        for &b in &drain1 {
            if let Some(Ok(CompanionFrame::ArmRequest(req))) = raw_dec.push_byte(b) {
                arms1.push(req);
            }
        }
        assert_eq!(
            arms1.len(),
            1,
            "competing submissions + wrong-boot rejection before drain must emit exactly 1 valid ArmRequest"
        );
        assert_eq!(arms1[0].seq, 1);
        assert_eq!(arms1[0].mcu_session_nonce, 0x4444_0001);

        // 2. Multi-threaded barrier-synchronized concurrent submissions across 4 cloned handles
        //    alternating ordinary and boot-specific APIs before writer drains (100 batches):
        //    every single batch emits exactly 1 valid raw ArmRequest with monotonically advancing seq.
        let rt_handle = tokio::runtime::Handle::current();
        for batch in 0..100u32 {
            captured.lock().unwrap().clear();
            let barrier = Arc::new(Barrier::new(4));
            let mut threads = Vec::with_capacity(4);
            for tid in 0..4usize {
                let h = handle.command_handle();
                let b = Arc::clone(&barrier);
                let rt = rt_handle.clone();
                threads.push(std::thread::spawn(move || {
                    let _enter = rt.enter();
                    b.wait();
                    if tid % 2 == 0 {
                        h.request_network_arm()
                    } else {
                        h.request_network_arm_for_boot(epoch)
                    }
                }));
            }
            for th in threads {
                assert!(
                    th.join().unwrap(),
                    "every concurrent valid submission in batch {batch} must return true"
                );
            }
            // Wrong-boot call after concurrent submissions must return false without displacing!
            assert!(!cmd2.request_network_arm_for_boot(epoch.wrapping_add(1)));

            for _ in 0..10 {
                tokio::task::yield_now().await;
            }
            let batch_bytes: Vec<u8> = captured.lock().unwrap().drain(..).collect();
            let mut batch_arms = Vec::new();
            for &b in &batch_bytes {
                if let Some(Ok(CompanionFrame::ArmRequest(req))) = raw_dec.push_byte(b) {
                    batch_arms.push(req);
                }
            }
            assert_eq!(
                batch_arms.len(),
                1,
                "concurrent 4-thread batch {batch} must emit exactly 1 valid raw ArmRequest frame"
            );
            assert_eq!(batch_arms[0].seq, 2 + batch);
        }

        let _ = handle.shutdown().await;
    }

    // spec: wire-link / Intent-preserving companion one-shot ArmRequest encoding and restart recovery
    #[tokio::test(start_paused = true)]
    async fn aborted_partial_arm_write_invalidates_cobs_body_across_all_splits_and_interrupted_recovery()
     {
        use bbwire::CompanionFrameDecoder;
        use std::collections::VecDeque;
        use std::task::{Context, Poll, Waker};

        struct GateState {
            blocked: bool,
            allow_bytes: Option<usize>,
            written: VecDeque<u8>,
            waker: Option<Waker>,
        }

        struct GatedTx(Arc<Mutex<GateState>>);

        impl AsyncWrite for GatedTx {
            fn poll_write(
                self: Pin<&mut Self>,
                cx: &mut Context<'_>,
                buf: &[u8],
            ) -> Poll<std::io::Result<usize>> {
                let mut st = self.0.lock().unwrap();
                if st.blocked {
                    st.waker = Some(cx.waker().clone());
                    return Poll::Pending;
                }
                if let Some(rem) = st.allow_bytes {
                    if rem == 0 {
                        st.waker = Some(cx.waker().clone());
                        return Poll::Pending;
                    }
                    let take = rem.min(buf.len());
                    st.written.extend(&buf[..take]);
                    st.allow_bytes = Some(rem - take);
                    return Poll::Ready(Ok(take));
                }
                st.written.extend(buf);
                Poll::Ready(Ok(buf.len()))
            }

            fn poll_flush(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }

            fn poll_shutdown(
                self: Pin<&mut Self>,
                _cx: &mut Context<'_>,
            ) -> Poll<std::io::Result<()>> {
                Poll::Ready(Ok(()))
            }
        }

        fn make_optional_quad_mux() -> CommandMux {
            let mut mux = CommandMux::new();
            mux.set_domain(VehicleDomain::Quadcopter);
            mux.set_rc_policy(RcPolicy::Optional);
            mux
        }

        fn feed_and_step(
            bytes: &[u8],
            t_mcu: u64,
            raw_dec: &mut CompanionFrameDecoder<MAX_COBS_BODY_LEN>,
            ep: &mut McuTrunkEndpoint<4>,
            mux: &mut CommandMux,
        ) -> (
            Vec<ArmRequestFrame>,
            Vec<CompanionFrame>,
            Option<Result<(), NetworkArmReject>>,
        ) {
            let mut raw_arms = Vec::new();
            let mut raw_frames = Vec::new();
            for &b in bytes {
                if let Some(Ok(frame)) = raw_dec.push_byte(b) {
                    if let CompanionFrame::ArmRequest(req) = frame {
                        raw_arms.push(req);
                    }
                    raw_frames.push(frame);
                }
            }
            let step = ep.ingest_rx_bytes(t_mcu, bytes);
            let arm_req = step.latest_arm_request.map(|(rx_us, req)| {
                let sync_ok =
                    ep.matches_recent_sent_pong(t_mcu, req.sync_ping_seq, req.sync_t3_mcu_us);
                (
                    rx_us,
                    NetworkArmRequest {
                        seq: req.seq,
                        timestamp_us: req.timestamp_us,
                        clock_locked: sync_ok,
                        vehicle_stationary: true,
                    },
                )
            });
            let (_out, arm_res) = bbcore::reflex::step_inputs(
                mux,
                core::iter::empty(),
                step.latest_command,
                arm_req,
                t_mcu,
            );
            (raw_arms, raw_frames, arm_res)
        }

        // Measure the exact encoded wire length of an ArmRequestFrame so every split 0..=len
        // (including len - 1, where only the trailing 0x00 delimiter is withheld) is swept.
        let arm_wire_len = {
            let mut probe_buf = [0u8; MAX_WIRE_FRAME_LEN];
            encode_companion_frame(
                &CompanionFrame::ArmRequest(ArmRequestFrame {
                    seq: 1,
                    mcu_session_nonce: 0x5555_0001,
                    timestamp_us: 200_000,
                    sync_ping_seq: 1,
                    sync_t3_mcu_us: 100_000,
                }),
                &mut probe_buf,
            )
            .unwrap()
            .len()
        };
        assert_eq!(arm_wire_len, 26);

        // 1. Exact reviewer stale-boundary reproduction across EVERY split 0..=arm_wire_len for
        //    BOTH request_network_arm() and request_network_arm_for_boot(epoch):
        //    Lock -> withhold MCU replies 187 ms -> send Disarmed then HoldPosition on successive
        //    ticks -> request arm -> deliver `split` of 26 bytes -> block remaining -> advance
        //    27 ms past stale boundary -> confirm !clock_locked -> release TX -> verify raw
        //    frames, MCU last_arm_seq floor, CommandMux armed/actuators, and next legitimate frame!
        for use_boot_api in [false, true] {
            for split in 0..=arm_wire_len {
                let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
                let gate = Arc::new(Mutex::new(GateState {
                    blocked: false,
                    allow_bytes: None,
                    written: VecDeque::new(),
                    waker: None,
                }));
                let handle = spawn_companion_trunk_io(
                    comp_rx,
                    GatedTx(Arc::clone(&gate)),
                    TrunkConfig::default(),
                )
                .unwrap();

                let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x5555_0001);
                let mut mux = make_optional_quad_mux();
                let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];
                let mut t_mcu = 100_000u64;

                let hw = ep.encode_hello(t_mcu, &mut mcu_buf).unwrap().to_vec();
                mcu_tx.write_all(&hw).await.unwrap();
                for _ in 0..5 {
                    tokio::task::yield_now().await;
                }
                for _ in 0..40 {
                    tokio::time::advance(Duration::from_millis(2)).await;
                    t_mcu += 2_000;
                    for _ in 0..5 {
                        tokio::task::yield_now().await;
                    }
                    let bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                    let _ = feed_and_step(&bytes, t_mcu, &mut raw_dec, &mut ep, &mut mux);
                    let mut pongs = Vec::new();
                    while ep.has_pending_pong() {
                        let pw = ep
                            .encode_next_pong(t_mcu + 20, &mut mcu_buf)
                            .unwrap()
                            .unwrap();
                        pongs.extend_from_slice(pw);
                    }
                    if !pongs.is_empty() {
                        tokio::time::advance(Duration::from_micros(200)).await;
                        t_mcu += 200;
                        mcu_tx.write_all(&pongs).await.unwrap();
                        for _ in 0..5 {
                            tokio::task::yield_now().await;
                        }
                    }
                    if handle.latest_health().clock_locked {
                        break;
                    }
                }
                assert!(
                    handle.latest_health().clock_locked,
                    "expected clock_locked (use_boot_api={use_boot_api}, split={split}, health={:?})",
                    handle.latest_health()
                );
                let epoch = handle.observe_state().boot_session_epoch;

                // Withhold MCU replies for 187 ms while delivering Disarmed then HoldPosition on
                // successive ticks so the MCU still holds a fresh recent Pong and neutral command!
                assert!(handle.set_command_mode(CompanionMode::Disarmed));
                tokio::time::advance(Duration::from_millis(90)).await;
                t_mcu += 90_000;
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
                let b_disarm: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                let _ = feed_and_step(&b_disarm, t_mcu, &mut raw_dec, &mut ep, &mut mux);

                assert!(handle.set_command_mode(CompanionMode::HoldPosition));
                tokio::time::advance(Duration::from_millis(97)).await;
                t_mcu += 97_000;
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
                let b_hold: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                let _ = feed_and_step(&b_hold, t_mcu, &mut raw_dec, &mut ep, &mut mux);
                handle.clear_command_mode();
                assert!(handle.latest_health().clock_locked);

                // Gate TX to deliver exactly `split` bytes of the ArmRequestFrame.
                {
                    let mut st = gate.lock().unwrap();
                    st.written.clear();
                    st.blocked = false;
                    st.allow_bytes = Some(split);
                }
                let submitted = if use_boot_api {
                    handle.request_network_arm_for_boot(epoch)
                } else {
                    handle.request_network_arm()
                };
                assert!(submitted);
                for _ in 0..8 {
                    tokio::task::yield_now().await;
                }
                let pre_stale_bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                assert_eq!(
                    pre_stale_bytes.len(),
                    split,
                    "expected exact split={split} bytes before stall (use_boot_api={use_boot_api})"
                );
                let (pre_arms, _, pre_res) =
                    feed_and_step(&pre_stale_bytes, t_mcu, &mut raw_dec, &mut ep, &mut mux);

                // Advance 27 ms past the 200 ms stale boundary (187 + 27 = 214 ms) and verify
                // clock_locked == false before releasing TX.
                tokio::time::advance(Duration::from_millis(27)).await;
                t_mcu += 27_000;
                for _ in 0..6 {
                    tokio::task::yield_now().await;
                }
                if split < arm_wire_len {
                    assert!(
                        !handle.latest_health().clock_locked,
                        "expected stale_or_arm_guard to abort partial write and publish !clock_locked (split={split}, use_boot_api={use_boot_api})"
                    );
                } else {
                    assert!(
                        !handle.observe_state().health.clock_locked,
                        "expected !clock_locked past stale boundary (split={split}, use_boot_api={use_boot_api})"
                    );
                }

                // Release TX and drain post-stale frames into the SAME decoder + endpoint + mux.
                {
                    let mut st = gate.lock().unwrap();
                    st.allow_bytes = None;
                    if let Some(w) = st.waker.take() {
                        w.wake();
                    }
                }
                let mut post_arms = Vec::new();
                let mut post_frames = Vec::new();
                let mut post_res = None;
                for _ in 0..20 {
                    tokio::time::advance(Duration::from_millis(2)).await;
                    t_mcu += 2_000;
                    for _ in 0..4 {
                        tokio::task::yield_now().await;
                    }
                    let post_bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                    if !post_bytes.is_empty() {
                        let (arms, frames, res) =
                            feed_and_step(&post_bytes, t_mcu, &mut raw_dec, &mut ep, &mut mux);
                        post_arms.extend(arms);
                        post_frames.extend(frames);
                        if res.is_some() {
                            post_res = res;
                        }
                    }
                }

                if split < arm_wire_len {
                    assert!(
                        pre_arms.is_empty() && post_arms.is_empty(),
                        "canceled partial arm write (split={split}, use_boot_api={use_boot_api}) must decode 0 raw ArmRequest frames: pre={pre_arms:?}, post={post_arms:?}"
                    );
                    assert_eq!(
                        ep.last_arm_seq(),
                        None,
                        "endpoint floor must remain None for split={split}"
                    );
                    assert!(
                        pre_res.is_none() && post_res.is_none(),
                        "mux must see no ArmRequest for split={split}"
                    );
                    assert!(!mux.is_armed(), "quad must stay disarmed for split={split}");
                    let out = mux.step(t_mcu);
                    let mix = bbcore::mix_safe_envelope(
                        VehicleDomain::Quadcopter,
                        &out.safe_envelope(),
                        bbcore::BodyFeedback::level_at_rest(),
                    );
                    assert_eq!(mix.actuators, [0.0; 9]);
                    assert!(
                        post_frames.iter().any(|f| matches!(
                            f,
                            CompanionFrame::Ping(_) | CompanionFrame::Hello(_)
                        )),
                        "next legitimate frame must decode cleanly after COBS_ABORT_RESYNC (split={split})"
                    );
                } else {
                    // Transport boundary: when all 26 bytes including trailing 0x00 were delivered
                    // BEFORE stale invalidation, the request completed legally before abort.
                    assert_eq!(pre_arms.len(), 1);
                    assert_eq!(pre_arms[0].seq, 1);
                    assert!(post_arms.is_empty());
                    assert_eq!(ep.last_arm_seq(), Some(1));
                    assert_eq!(pre_res, Some(Ok(())));
                    assert!(mux.is_armed());
                    let out = mux.step(t_mcu);
                    let mix = bbcore::mix_safe_envelope(
                        VehicleDomain::Quadcopter,
                        &out.safe_envelope(),
                        bbcore::BodyFeedback::level_at_rest(),
                    );
                    assert_eq!(mix, bbcore::DomainMixOutput::armed_idle());
                }

                let _ = handle.shutdown().await;
            }
        }

        // 2. Arm-guard 242 ms intent-expiry split sweep (0..=arm_wire_len) and boot-change
        //    (BootEpochMismatch) split sweep (0..=arm_wire_len) for BOTH APIs!
        for is_reboot_case in [false, true] {
            for use_boot_api in [false, true] {
                for split in 0..=arm_wire_len {
                    let (mut mcu_tx, comp_rx) = tokio::io::duplex(4096);
                    let gate = Arc::new(Mutex::new(GateState {
                        blocked: false,
                        allow_bytes: None,
                        written: VecDeque::new(),
                        waker: None,
                    }));
                    let handle = spawn_companion_trunk_io(
                        comp_rx,
                        GatedTx(Arc::clone(&gate)),
                        TrunkConfig {
                            write_timeout_us: 2_000_000,
                            ..TrunkConfig::default()
                        },
                    )
                    .unwrap();

                    let mut ep = McuTrunkEndpoint::<4>::with_session_nonce(0x6666_0001);
                    let mut mux = make_optional_quad_mux();
                    let mut raw_dec = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                    let mut mcu_buf = [0u8; MAX_WIRE_FRAME_LEN];
                    let mut t_mcu = 100_000u64;

                    let hw = ep.encode_hello(t_mcu, &mut mcu_buf).unwrap().to_vec();
                    mcu_tx.write_all(&hw).await.unwrap();
                    for _ in 0..5 {
                        tokio::task::yield_now().await;
                    }
                    for _ in 0..40 {
                        tokio::time::advance(Duration::from_millis(2)).await;
                        t_mcu += 2_000;
                        for _ in 0..5 {
                            tokio::task::yield_now().await;
                        }
                        let bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                        let _ = feed_and_step(&bytes, t_mcu, &mut raw_dec, &mut ep, &mut mux);
                        let mut pongs = Vec::new();
                        while ep.has_pending_pong() {
                            let pw = ep
                                .encode_next_pong(t_mcu + 20, &mut mcu_buf)
                                .unwrap()
                                .unwrap();
                            pongs.extend_from_slice(pw);
                        }
                        if !pongs.is_empty() {
                            tokio::time::advance(Duration::from_micros(200)).await;
                            t_mcu += 200;
                            mcu_tx.write_all(&pongs).await.unwrap();
                            for _ in 0..5 {
                                tokio::task::yield_now().await;
                            }
                        }
                        if handle.latest_health().clock_locked {
                            break;
                        }
                    }
                    assert!(
                        handle.latest_health().clock_locked,
                        "expected clock_locked (reboot={is_reboot_case}, use_boot_api={use_boot_api}, split={split}, health={:?})",
                        handle.latest_health()
                    );
                    let epoch = handle.observe_state().boot_session_epoch;

                    {
                        let mut st = gate.lock().unwrap();
                        st.written.clear();
                        st.blocked = false;
                        st.allow_bytes = Some(split);
                    }
                    let submitted = if use_boot_api {
                        handle.request_network_arm_for_boot(epoch)
                    } else {
                        handle.request_network_arm()
                    };
                    assert!(submitted);
                    for _ in 0..8 {
                        tokio::task::yield_now().await;
                    }
                    let pre_bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                    assert_eq!(pre_bytes.len(), split);
                    let (pre_arms, _, _) =
                        feed_and_step(&pre_bytes, t_mcu, &mut raw_dec, &mut ep, &mut mux);

                    if is_reboot_case {
                        // Reboot MCU with a new session nonce while the remaining bytes are stalled.
                        ep.reseed_session_nonce(0x6666_0002);
                        tokio::time::advance(Duration::from_millis(10)).await;
                        t_mcu = 10_000;
                        let hw2 = ep.encode_hello(t_mcu, &mut mcu_buf).unwrap().to_vec();
                        mcu_tx.write_all(&hw2).await.unwrap();
                        for _ in 0..8 {
                            tokio::task::yield_now().await;
                        }
                        assert_ne!(handle.observe_state().boot_session_epoch, epoch);
                    } else {
                        // Keep transport alive with unchanged Hello every 80 ms across 242 ms.
                        for step_ms in [80u64, 80, 82] {
                            tokio::time::advance(Duration::from_millis(step_ms)).await;
                            t_mcu += step_ms * 1_000;
                            let hw_keep = ep.encode_hello(t_mcu, &mut mcu_buf).unwrap().to_vec();
                            mcu_tx.write_all(&hw_keep).await.unwrap();
                            for _ in 0..5 {
                                tokio::task::yield_now().await;
                            }
                        }
                    }

                    {
                        let mut st = gate.lock().unwrap();
                        st.allow_bytes = None;
                        if let Some(w) = st.waker.take() {
                            w.wake();
                        }
                    }
                    let mut post_arms = Vec::new();
                    let mut post_frames = Vec::new();
                    for _ in 0..20 {
                        tokio::time::advance(Duration::from_millis(2)).await;
                        t_mcu += 2_000;
                        for _ in 0..4 {
                            tokio::task::yield_now().await;
                        }
                        let post_bytes: Vec<u8> = gate.lock().unwrap().written.drain(..).collect();
                        if !post_bytes.is_empty() {
                            let (arms, frames, _) =
                                feed_and_step(&post_bytes, t_mcu, &mut raw_dec, &mut ep, &mut mux);
                            post_arms.extend(arms);
                            post_frames.extend(frames);
                        }
                    }

                    if split < arm_wire_len {
                        assert!(
                            pre_arms.is_empty() && post_arms.is_empty(),
                            "partial abort (reboot={is_reboot_case}, boot_api={use_boot_api}, split={split}) leaked ArmRequest: pre={pre_arms:?}, post={post_arms:?}"
                        );
                        assert_eq!(ep.last_arm_seq(), None);
                        assert!(!mux.is_armed());
                        assert!(
                            post_frames.iter().any(|f| {
                                matches!(f, CompanionFrame::Ping(_) | CompanionFrame::Hello(_))
                            }),
                            "next legitimate frame must decode cleanly (reboot={is_reboot_case}, split={split})"
                        );
                    } else {
                        assert_eq!(pre_arms.len(), 1);
                        assert!(post_arms.is_empty());
                    }

                    let _ = handle.shutdown().await;
                }
            }
        }

        // 3. Interrupted recovery + WriteOutcome::TimedOut on 25-of-26-byte partial arm write:
        //    Write #1 aborts after 25 of 26 bytes -> need_resync = true.
        //    Write #2 starts COBS_ABORT_RESYNC, delivers only 12 bytes, then times out ->
        //    need_resync MUST stay true!
        //    Write #3 (legitimate Ping) delivers full COBS_ABORT_RESYNC + Ping -> need_resync = false;
        //    concatenated wire stream yields 0 ArmRequest frames, exact FrameOverflow, and intact Ping!
        let boot = Instant::now();
        let core_ir = Arc::new(Mutex::new(CompanionTrunkCore::with_session_nonce(
            200_000,
            DEFAULT_MAX_RTT_US,
            500,
            0xCAFE_9001,
        )));
        let mut ep_ir = McuTrunkEndpoint::<4>::with_session_nonce(0x9999_0001);
        let mut buf_ir = [0u8; MAX_WIRE_FRAME_LEN];
        let mut mcu_buf_ir = [0u8; MAX_WIRE_FRAME_LEN];
        let h_ir = ep_ir.encode_hello(1_000, &mut mcu_buf_ir).unwrap().to_vec();
        core_ir.lock().unwrap().ingest_rx_bytes(0, &h_ir);
        let p_ir = core_ir
            .lock()
            .unwrap()
            .encode_ping(0, &mut buf_ir)
            .unwrap()
            .to_vec();
        let _ = ep_ir.ingest_rx_bytes(1_050, &p_ir);
        let pong_ir = ep_ir
            .encode_next_pong(1_080, &mut mcu_buf_ir)
            .unwrap()
            .unwrap()
            .to_vec();
        tokio::time::advance(Duration::from_micros(200)).await;
        core_ir.lock().unwrap().ingest_rx_bytes(200, &pong_ir);
        let intent_ir = core_ir.lock().unwrap().begin_arm_request(200).unwrap();
        let guard_ir = intent_ir.write_guard();
        let arm_ir = core_ir
            .lock()
            .unwrap()
            .encode_arm_request(200, intent_ir, &mut buf_ir)
            .unwrap()
            .unwrap()
            .to_vec();
        assert_eq!(arm_ir.last().copied(), Some(0x00));
        let arm_ir_body_len = arm_ir.len() - 1;

        let gate_ir = Arc::new(Mutex::new(GateState {
            blocked: false,
            allow_bytes: Some(arm_ir_body_len),
            written: VecDeque::new(),
            waker: None,
        }));
        let (_purge_tx_ir, mut purge_rx_ir) = watch::channel(0u64);
        let (_stop_tx_ir, mut stop_rx_ir) = watch::channel(false);
        let mut w_ir = GatedTx(Arc::clone(&gate_ir));
        let mut need_resync = false;
        let out1 = write_frame_bounded_guarded(
            &mut w_ir,
            &arm_ir,
            Duration::from_millis(10),
            boot,
            &core_ir,
            &mut purge_rx_ir,
            &mut stop_rx_ir,
            &mut need_resync,
            Some(guard_ir.boot_session_epoch),
            Some(guard_ir),
        )
        .await;
        assert_eq!(out1, WriteOutcome::TimedOut);
        assert!(need_resync);
        assert_eq!(gate_ir.lock().unwrap().written.len(), arm_ir_body_len);

        // Write #2: interrupted after 12 bytes of COBS_ABORT_RESYNC -> must preserve need_resync!
        gate_ir.lock().unwrap().allow_bytes = Some(12);
        let ping_ok = core_ir
            .lock()
            .unwrap()
            .encode_ping(elapsed_us(boot), &mut buf_ir)
            .unwrap()
            .to_vec();
        let out2 = write_frame_bounded(
            &mut w_ir,
            &ping_ok,
            Duration::from_millis(10),
            boot,
            &core_ir,
            &mut purge_rx_ir,
            &mut stop_rx_ir,
            &mut need_resync,
            None,
        )
        .await;
        assert_eq!(out2, WriteOutcome::TimedOut);
        assert!(
            need_resync,
            "interrupted COBS_ABORT_RESYNC recovery must keep need_resync = true"
        );
        assert_eq!(gate_ir.lock().unwrap().written.len(), arm_ir_body_len + 12);

        // Write #3: unblocked legitimate Ping completes COBS_ABORT_RESYNC + Ping!
        gate_ir.lock().unwrap().allow_bytes = None;
        let out3 = write_frame_bounded(
            &mut w_ir,
            &ping_ok,
            Duration::from_millis(10),
            boot,
            &core_ir,
            &mut purge_rx_ir,
            &mut stop_rx_ir,
            &mut need_resync,
            None,
        )
        .await;
        assert_eq!(out3, WriteOutcome::Delivered);
        assert!(!need_resync);

        let full_stream: Vec<u8> = gate_ir.lock().unwrap().written.drain(..).collect();
        let mut dec_ir = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut saw_overflow = false;
        let mut decoded_frames = Vec::new();
        for &b in &full_stream {
            match dec_ir.push_byte(b) {
                Some(Ok(f)) => decoded_frames.push(f),
                Some(Err(bbwire::DecodeError::FrameOverflow)) => saw_overflow = true,
                Some(Err(other)) => panic!("unexpected decode error: {other:?}"),
                None => {}
            }
        }
        assert!(saw_overflow, "aborted 25-byte arm prefix must overflow");
        assert!(
            !decoded_frames
                .iter()
                .any(|f| matches!(f, CompanionFrame::ArmRequest(_))),
            "aborted 25-byte arm prefix must never decode as ArmRequest: {decoded_frames:?}"
        );
        assert_eq!(decoded_frames.len(), 1);
        assert!(matches!(decoded_frames[0], CompanionFrame::Ping(_)));
    }

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[tokio::test]
    async fn power_watch_unavailable_propagates_across_observe_eof_fatal_tx_and_shutdown() {
        let sample = PowerTelemetry::Sample {
            voltage_mv: 50_400,
            current_ma: Some(10_000),
        };
        let base_cfg = TrunkConfig {
            // Long intervals guarantee zero intervening RX/TX writer ticks between the power watch
            // transition and EOF / fatal TX / shutdown.
            ping_interval_us: 60_000_000,
            command_interval_us: 60_000_000,
            stale_timeout_us: 60_000_000,
            write_timeout_us: 100_000,
            tap_capacity: Some(32),
            ..TrunkConfig::default()
        };

        // 1. Reader EOF: Sample -> Unavailable with zero intervening traffic.
        {
            let (power_tx, power_rx) = watch::channel(sample);
            let (comp_rx, mcu_tx) = tokio::io::duplex(1024);
            let (comp_tx, _mcu_rx) = tokio::io::duplex(1024);
            let handle = spawn_companion_trunk_io_with_power_watch_and_tx_discard(
                comp_rx,
                comp_tx,
                base_cfg.clone(),
                || Ok(()),
                power_rx,
            )
            .unwrap();
            let mut health_rx = handle.health_receiver();
            let mut tap_rx = handle.tap_receiver().unwrap();
            assert_eq!(handle.observe_state().health.power, sample);
            assert_eq!(handle.latest_health().power, sample);

            power_tx.send(PowerTelemetry::Unavailable).unwrap();
            assert_eq!(
                handle.observe_state().health.power,
                PowerTelemetry::Unavailable
            );
            assert_eq!(handle.latest_health().power, PowerTelemetry::Unavailable);

            drop(mcu_tx);
            loop {
                let snap = *health_rx.borrow_and_update();
                if snap.transport_closed {
                    assert_eq!(snap.power, PowerTelemetry::Unavailable);
                    break;
                }
                health_rx.changed().await.unwrap();
            }
            let mut saw_terminal_tap = false;
            while let Ok(ev) = tap_rx.try_recv() {
                if let TrunkTapEvent::Health { health, .. } = ev
                    && health.transport_closed
                {
                    assert_eq!(health.power, PowerTelemetry::Unavailable);
                    saw_terminal_tap = true;
                }
            }
            assert!(saw_terminal_tap, "EOF must emit terminal tap health event");
            let final_snap = handle.shutdown().await;
            assert!(final_snap.transport_closed);
            assert_eq!(final_snap.power, PowerTelemetry::Unavailable);
        }

        // 2. Fatal TX I/O error: Sample -> Unavailable with zero intervening traffic.
        {
            let (power_tx, power_rx) = watch::channel(sample);
            let (comp_rx, _mcu_tx) = tokio::io::duplex(1024);
            let (comp_tx, mcu_rx) = tokio::io::duplex(1024);
            let cfg_tx = TrunkConfig {
                ping_interval_us: 20_000,
                command_interval_us: 60_000_000,
                stale_timeout_us: 60_000_000,
                write_timeout_us: 100_000,
                tap_capacity: Some(32),
                ..TrunkConfig::default()
            };
            let handle = spawn_companion_trunk_io_with_power_watch_and_tx_discard(
                comp_rx,
                comp_tx,
                cfg_tx,
                || Ok(()),
                power_rx,
            )
            .unwrap();
            let mut health_rx = handle.health_receiver();
            let mut tap_rx = handle.tap_receiver().unwrap();
            // Let initial Ping deliver so the writer has published Sample into health_rx.
            loop {
                let snap = *health_rx.borrow_and_update();
                if snap.tx_pings_sent >= 1 {
                    assert_eq!(snap.power, sample);
                    break;
                }
                health_rx.changed().await.unwrap();
            }

            power_tx.send(PowerTelemetry::Unavailable).unwrap();
            assert_eq!(
                handle.observe_state().health.power,
                PowerTelemetry::Unavailable
            );
            drop(mcu_rx);
            loop {
                let snap = *health_rx.borrow_and_update();
                if snap.transport_closed {
                    assert_eq!(snap.power, PowerTelemetry::Unavailable);
                    break;
                }
                health_rx.changed().await.unwrap();
            }
            let mut saw_terminal_tap = false;
            while let Ok(ev) = tap_rx.try_recv() {
                if let TrunkTapEvent::Health { health, .. } = ev
                    && health.transport_closed
                {
                    assert_eq!(health.power, PowerTelemetry::Unavailable);
                    saw_terminal_tap = true;
                }
            }
            assert!(
                saw_terminal_tap,
                "fatal TX must emit terminal tap health event"
            );
            let final_snap = handle.shutdown().await;
            assert!(final_snap.transport_closed);
            assert_eq!(final_snap.power, PowerTelemetry::Unavailable);
        }

        // 2b. Writer purge (`on_tx_discard`) failure on TX write timeout: Sample -> Unavailable
        //     with no intervening RX/TX traffic must publish Unavailable in terminal health + tap.
        {
            let (power_tx, power_rx) = watch::channel(sample);
            let (comp_rx, _mcu_tx) = tokio::io::duplex(1024);
            // Tiny 1-byte duplex buffer with unread peer forces a bounded write timeout -> on_tx_discard Err.
            let (comp_tx, _mcu_rx_unread) = tokio::io::duplex(1);
            let cfg_purge = TrunkConfig {
                ping_interval_us: 20_000,
                command_interval_us: 60_000_000,
                stale_timeout_us: 60_000_000,
                write_timeout_us: 15_000,
                tap_capacity: Some(32),
                ..TrunkConfig::default()
            };
            let power_tx_cb = power_tx.clone();
            let handle = spawn_companion_trunk_io_with_power_watch_and_tx_discard(
                comp_rx,
                comp_tx,
                cfg_purge,
                move || {
                    // Transition watch right before purge fails, with zero intervening RX/TX.
                    let _ = power_tx_cb.send(PowerTelemetry::Unavailable);
                    Err(std::io::Error::other("simulated serial purge failure"))
                },
                power_rx,
            )
            .unwrap();
            let mut health_rx = handle.health_receiver();
            let mut tap_rx = handle.tap_receiver().unwrap();
            loop {
                let snap = *health_rx.borrow_and_update();
                if snap.transport_closed {
                    assert_eq!(snap.power, PowerTelemetry::Unavailable);
                    break;
                }
                health_rx.changed().await.unwrap();
            }
            let mut saw_terminal_tap = false;
            while let Ok(ev) = tap_rx.try_recv() {
                if let TrunkTapEvent::Health { health, .. } = ev
                    && health.transport_closed
                {
                    assert_eq!(health.power, PowerTelemetry::Unavailable);
                    saw_terminal_tap = true;
                }
            }
            assert!(
                saw_terminal_tap,
                "purge failure must emit terminal tap health event"
            );
            let final_snap = handle.shutdown().await;
            assert!(final_snap.transport_closed);
            assert_eq!(final_snap.power, PowerTelemetry::Unavailable);
            drop(power_tx);
        }

        // 3. Explicit shutdown: Sample -> Unavailable with zero intervening RX/TX traffic.
        {
            let (power_tx, power_rx) = watch::channel(sample);
            let (comp_rx, _mcu_tx) = tokio::io::duplex(1024);
            let (comp_tx, _mcu_rx) = tokio::io::duplex(1024);
            let handle = spawn_companion_trunk_io_with_power_watch_and_tx_discard(
                comp_rx,
                comp_tx,
                base_cfg.clone(),
                || Ok(()),
                power_rx,
            )
            .unwrap();
            let health_rx = handle.health_receiver();
            assert_eq!(handle.observe_state().health.power, sample);

            power_tx.send(PowerTelemetry::Unavailable).unwrap();
            assert_eq!(
                handle.observe_state().health.power,
                PowerTelemetry::Unavailable
            );
            assert_eq!(handle.latest_health().power, PowerTelemetry::Unavailable);

            let final_snap = handle.shutdown().await;
            assert_eq!(final_snap.power, PowerTelemetry::Unavailable);
            assert_eq!(health_rx.borrow().power, PowerTelemetry::Unavailable);
        }

        // 4. Fixed SITL power retains its fixed sample across observe_state, EOF, and shutdown.
        {
            let (comp_rx, mcu_tx) = tokio::io::duplex(1024);
            let (comp_tx, _mcu_rx) = tokio::io::duplex(1024);
            let handle =
                spawn_companion_trunk_io_with_power(comp_rx, comp_tx, base_cfg, sample).unwrap();
            let mut health_rx = handle.health_receiver();
            assert_eq!(handle.observe_state().health.power, sample);
            assert_eq!(handle.latest_health().power, sample);
            drop(mcu_tx);
            loop {
                let snap = *health_rx.borrow_and_update();
                if snap.transport_closed {
                    assert_eq!(snap.power, sample);
                    break;
                }
                health_rx.changed().await.unwrap();
            }
            let final_snap = handle.shutdown().await;
            assert_eq!(final_snap.power, sample);
        }
    }

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[tokio::test(start_paused = true)]
    async fn slow_power_task_join_past_stale_timeout_preserves_healthy_stop_and_reports_unavailable()
     {
        let sample = PowerTelemetry::Sample {
            voltage_mv: 50_400,
            current_ma: Some(10_000),
        };
        let cfg = TrunkConfig::default(); // stale_timeout_us = 200_000

        // Helper driving a duplex McuTrunkEndpoint until ClockSync locks and Healthy is reached.
        async fn run_to_healthy(
            mcu_rx: &mut tokio::io::DuplexStream,
            mcu_tx: &mut tokio::io::DuplexStream,
            ep: &mut McuTrunkEndpoint<8>,
            health_rx: &mut watch::Receiver<TrunkHealthSnapshot>,
            mcu_time_us: &mut u64,
        ) {
            let mut out_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let mut rx_buf = [0u8; 2048];
            let hello = ep.encode_hello(*mcu_time_us, &mut out_buf).unwrap();
            mcu_tx.write_all(hello).await.unwrap();
            for _ in 0..40 {
                let telem = sample_mcu_telemetry(*mcu_time_us, ControlAuthority::McuFailsafe, 0, 0);
                let telem_wire = ep.encode_telemetry(telem, &mut out_buf).unwrap();
                mcu_tx.write_all(telem_wire).await.unwrap();
                if let Ok(Ok(n)) =
                    tokio::time::timeout(Duration::from_millis(30), mcu_rx.read(&mut rx_buf)).await
                    && n > 0
                {
                    let step = ep.ingest_rx_bytes(*mcu_time_us, &rx_buf[..n]);
                    if step.pongs_queued > 0
                        && let Ok(Some(pong_wire)) = ep.encode_next_pong(*mcu_time_us, &mut out_buf)
                    {
                        mcu_tx.write_all(pong_wire).await.unwrap();
                    }
                }
                tokio::task::yield_now().await;
                let snap = *health_rx.borrow_and_update();
                if snap.state == LinkHealthState::Healthy && snap.clock_locked {
                    return;
                }
                tokio::time::sleep(Duration::from_millis(25)).await;
                *mcu_time_us += 25_000;
            }
            panic!("duplex trunk must reach Healthy + clock_locked");
        }

        // 1. Healthy stop with a real power_task finishing an in-flight poll 250 ms (> 200 ms
        //    stale_timeout_us) after stop with Unavailable: final serial state, last_rx_age_us,
        //    clock_locked, and CLI outcome.healthy must stay preserved while both the returned
        //    snapshot and cloned health_rx observe Unavailable.
        {
            let (comp_rx, mut mcu_tx) = tokio::io::duplex(4096);
            let (comp_tx, mut mcu_rx) = tokio::io::duplex(4096);
            let handle = spawn_companion_trunk_io_with_power_poller(
                comp_rx,
                comp_tx,
                cfg.clone(),
                move |mut shutdown_rx| {
                    let (power_tx, power_rx) = watch::channel(sample);
                    let task = tokio::spawn(async move {
                        let _ = shutdown_rx.changed().await;
                        // Simulate an in-flight blocking I²C poll finishing 250 ms (> 200 ms)
                        // after serial tasks have stopped, publishing Unavailable on failure.
                        tokio::time::sleep(Duration::from_millis(250)).await;
                        let _ = power_tx.send(PowerTelemetry::Unavailable);
                    });
                    (power_rx, task)
                },
            )
            .unwrap();

            let mut health_rx = handle.health_receiver();
            let mut ep = McuTrunkEndpoint::<8>::with_session_nonce(91);
            let mut mcu_time_us = 100_000u64;
            run_to_healthy(
                &mut mcu_rx,
                &mut mcu_tx,
                &mut ep,
                &mut health_rx,
                &mut mcu_time_us,
            )
            .await;

            let pre_stop = handle.latest_health();
            assert_eq!(pre_stop.state, LinkHealthState::Healthy);
            assert!(pre_stop.clock_locked);
            assert!(!pre_stop.transport_closed);
            assert_eq!(pre_stop.power, sample);
            assert!(
                pre_stop
                    .last_rx_age_us
                    .is_some_and(|age| age < cfg.stale_timeout_us)
            );

            let (stop_tx, stop_rx) = tokio::sync::oneshot::channel::<()>();
            let driver = tokio::spawn(drive_trunk_until_exit_or(handle, None, async move {
                let _ = stop_rx.await;
            }));
            stop_tx.send(()).unwrap();
            let outcome = driver.await.unwrap();

            assert!(
                outcome.healthy,
                "delayed power task join past 200 ms must not turn a healthy stop into failure"
            );
            assert_eq!(outcome.snapshot.state, LinkHealthState::Healthy);
            assert!(!outcome.snapshot.transport_closed);
            assert!(outcome.snapshot.clock_locked);
            assert!(
                outcome
                    .snapshot
                    .last_rx_age_us
                    .is_some_and(|age| age < cfg.stale_timeout_us),
                "last_rx_age_us must reflect serial stop time, not power-task join delay: {:?}",
                outcome.snapshot.last_rx_age_us
            );
            assert_eq!(outcome.snapshot.power, PowerTelemetry::Unavailable);

            let sub_snap = *health_rx.borrow();
            assert_eq!(sub_snap.state, LinkHealthState::Healthy);
            assert_eq!(sub_snap.power, PowerTelemetry::Unavailable);
            assert_eq!(sub_snap.last_rx_age_us, outcome.snapshot.last_rx_age_us);
        }

        // 2. Actual stale link (MCU silent > 200 ms BEFORE stop) must still fail even with fast
        //    power_task shutdown.
        {
            let (comp_rx, mut mcu_tx) = tokio::io::duplex(4096);
            let (comp_tx, mut mcu_rx) = tokio::io::duplex(4096);
            let handle = spawn_companion_trunk_io_with_power_poller(
                comp_rx,
                comp_tx,
                cfg.clone(),
                move |mut shutdown_rx| {
                    let (_power_tx, power_rx) = watch::channel(sample);
                    let task = tokio::spawn(async move {
                        let _ = shutdown_rx.changed().await;
                    });
                    (power_rx, task)
                },
            )
            .unwrap();

            let mut health_rx = handle.health_receiver();
            let mut ep = McuTrunkEndpoint::<8>::with_session_nonce(92);
            let mut mcu_time_us = 100_000u64;
            run_to_healthy(
                &mut mcu_rx,
                &mut mcu_tx,
                &mut ep,
                &mut health_rx,
                &mut mcu_time_us,
            )
            .await;

            // Stop MCU traffic and let the running trunk cross stale_timeout_us naturally.
            tokio::time::sleep(Duration::from_millis(260)).await;
            let outcome = drive_trunk_until_exit_or(handle, None, async {}).await;
            assert!(!outcome.healthy, "actual stale link must still fail");
            assert_eq!(outcome.snapshot.state, LinkHealthState::Stale);
            assert!(!outcome.snapshot.transport_closed);
            assert_eq!(outcome.snapshot.power, sample);
        }

        // 3. Actual EOF before stop must still fail with transport_closed + Offline + Unavailable.
        {
            let (comp_rx, mut mcu_tx) = tokio::io::duplex(4096);
            let (comp_tx, mut mcu_rx) = tokio::io::duplex(4096);
            let handle = spawn_companion_trunk_io_with_power_poller(
                comp_rx,
                comp_tx,
                cfg,
                move |mut shutdown_rx| {
                    let (power_tx, power_rx) = watch::channel(sample);
                    let task = tokio::spawn(async move {
                        let _ = shutdown_rx.changed().await;
                        let _ = power_tx.send(PowerTelemetry::Unavailable);
                    });
                    (power_rx, task)
                },
            )
            .unwrap();

            let mut health_rx = handle.health_receiver();
            let mut ep = McuTrunkEndpoint::<8>::with_session_nonce(93);
            let mut mcu_time_us = 100_000u64;
            run_to_healthy(
                &mut mcu_rx,
                &mut mcu_tx,
                &mut ep,
                &mut health_rx,
                &mut mcu_time_us,
            )
            .await;

            drop(mcu_tx);
            let outcome = drive_trunk_until_exit_or(handle, None, std::future::pending()).await;
            assert!(!outcome.healthy, "EOF must fail");
            assert!(outcome.snapshot.transport_closed);
            assert_eq!(outcome.snapshot.state, LinkHealthState::Stale);
            assert_eq!(outcome.snapshot.power, PowerTelemetry::Unavailable);
        }
    }

    // spec: wire-link / Companion boot-session ParamSnapshot caching and arm_blockers exposure
    #[test]
    fn companion_trunk_core_validates_param_snapshot_session_nonce_and_clears_atomically_on_reboot()
    {
        use bbwire::{ParamSnapshotValues, encode_mcu_frame};

        let make_snap = |nonce: u32, generation: u32| ParamSnapshot {
            session_nonce: nonce,
            param_status: ParamLoadStatus::Loaded,
            generation,
            values: Some(ParamSnapshotValues {
                gyro_bias_rad_s: [0.0; 3],
                accel_bias_m_s2: [0.0; 3],
                accel_scale: [1.0; 3],
                imu_rotation: 1,
                vehicle_domain: 0,
                actuator_pwm_hz: 400,
                rc_receiver_mode: 2,
                rc_policy: 0,
                trunk_baud: 0,
                gains: [
                    0.50, 0.35, 0.45, 0.52, 2.0, 0.2, 0.15, 4.5, 0.15, 0.25, 6.0, 2.0, 0.3, 0.25,
                    1.5, 4.0, 1.5, 0.35, 0.3, 0.2,
                ],
            }),
        };

        let mut core = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let (tap_tx, mut tap_rx) = broadcast::channel(16);
        core.set_tap(tap_tx);
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Pre-Hello ParamSnapshot is ignored without caching or publishing to the tap.
        let pre_snap = make_snap(100, 1);
        let w = encode_mcu_frame(&McuFrame::ParamSnapshot(pre_snap), &mut buf).unwrap();
        assert_eq!(core.ingest_rx_bytes(10_000, w), None);
        assert_eq!(core.observe_state(10_000).param_snapshot, None);
        assert!(tap_rx.try_recv().is_err());

        // 2. Hello(nonce A=100) establishes boot epoch 1; mismatched nonce B=200 is ignored.
        let hello_a = HelloFrame::current(100);
        let w = encode_mcu_frame(&McuFrame::Hello(hello_a), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(20_000, w);
        let epoch_a = core.observe_state(20_000).boot_session_epoch;
        assert_eq!(epoch_a, 1);

        let wrong_snap = make_snap(200, 2);
        let w = encode_mcu_frame(&McuFrame::ParamSnapshot(wrong_snap), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(25_000, w);
        assert_eq!(core.observe_state(25_000).param_snapshot, None);
        assert!(tap_rx.try_recv().is_err());

        // 3. Matching ParamSnapshot(nonce A=100) + McuTelemetry with non-zero arm_blockers appear
        //    together atomically on observe_state().
        let snap_a = make_snap(100, 3);
        let w = encode_mcu_frame(&McuFrame::ParamSnapshot(snap_a), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(30_000, w);
        let mut telem_a = sample_mcu_telemetry(500_000, ControlAuthority::McuFailsafe, 0, 0);
        telem_a.arm_blockers =
            bbwire::ARM_BLOCKER_RC_LINK_LOST | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY;
        let w = encode_mcu_frame(&McuFrame::Telemetry(telem_a), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(35_000, w);

        let obs = core.observe_state(35_000);
        assert_eq!(obs.boot_session_epoch, epoch_a);
        assert_eq!(obs.param_snapshot, Some((snap_a, 30_000)));
        assert_eq!(obs.telemetry, Some((telem_a, 35_000)));
        assert_eq!(
            obs.telemetry.unwrap().0.arm_blockers,
            bbwire::ARM_BLOCKER_RC_LINK_LOST | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY
        );
        assert!(matches!(
            tap_rx.try_recv(),
            Ok(TrunkTapEvent::ParamSnapshot {
                rx_companion_us: 30_000,
                snapshot,
                ..
            }) if snapshot == snap_a
        ));

        // 4. Reboot via Hello(nonce C=300) clears both param_snapshot and telemetry atomically.
        let hello_c = HelloFrame::current(300);
        let w = encode_mcu_frame(&McuFrame::Hello(hello_c), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(40_000, w);
        let obs_after_hello = core.observe_state(40_000);
        assert_eq!(obs_after_hello.boot_session_epoch, epoch_a + 1);
        assert_eq!(obs_after_hello.param_snapshot, None);
        assert_eq!(obs_after_hello.telemetry, None);

        // 5. Reboot via McuTelemetry uptime regression also clears cached ParamSnapshot.
        let snap_c = make_snap(300, 4);
        let w = encode_mcu_frame(&McuFrame::ParamSnapshot(snap_c), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(45_000, w);
        let telem_c = sample_mcu_telemetry(800_000, ControlAuthority::McuFailsafe, 0, 0);
        let w = encode_mcu_frame(&McuFrame::Telemetry(telem_c), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(50_000, w);
        assert_eq!(
            core.observe_state(50_000).param_snapshot,
            Some((snap_c, 45_000))
        );

        let regressed = sample_mcu_telemetry(10_000, ControlAuthority::McuFailsafe, 0, 0);
        let w = encode_mcu_frame(&McuFrame::Telemetry(regressed), &mut buf).unwrap();
        let _ = core.ingest_rx_bytes(55_000, w);
        let obs_reg = core.observe_state(55_000);
        assert_eq!(obs_reg.boot_session_epoch, epoch_a + 2);
        assert_eq!(obs_reg.param_snapshot, None);
        assert_eq!(obs_reg.telemetry, Some((regressed, 55_000)));
    }

    // spec: wire-link / Wire v8 read-only ParamSnapshot frame and McuTelemetry arm_blockers
    #[test]
    fn companion_trunk_core_ignored_param_snapshot_never_extends_liveness_or_counters() {
        use bbwire::{ParamLoadStatus, ParamSnapshot, ParamSnapshotValues, PongFrame};

        let make_loaded = |nonce: u32, generation: u32| ParamSnapshot {
            session_nonce: nonce,
            param_status: ParamLoadStatus::Loaded,
            generation,
            values: Some(ParamSnapshotValues {
                gyro_bias_rad_s: [0.0; 3],
                accel_bias_m_s2: [0.0; 3],
                accel_scale: [1.0; 3],
                imu_rotation: 0,
                vehicle_domain: 1,
                actuator_pwm_hz: 50,
                rc_receiver_mode: 2,
                rc_policy: 0,
                trunk_baud: 0,
                gains: [
                    0.50, 0.35, 0.45, 0.52, 2.0, 0.2, 0.15, 4.5, 0.15, 0.25, 6.0, 2.0, 0.3, 0.25,
                    1.5, 4.0, 1.5, 0.35, 0.3, 0.2,
                ],
            }),
        };

        let establish_locked_session = || {
            let mut core = CompanionTrunkCore::new(
                COMPANION_TIMEOUT_US,
                DEFAULT_MAX_RTT_US,
                DEFAULT_MAX_SLEW_US,
            );
            let (tap_tx, tap_rx) = broadcast::channel(16);
            core.set_tap(tap_tx);
            let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

            // Hello(100) at 10_000 us, Ping at 10_050 us, matched Pong at 10_200 us -> locked.
            let hello = HelloFrame::current(100);
            let w = encode_mcu_frame(&McuFrame::Hello(hello), &mut buf).unwrap();
            let _ = core.ingest_rx_bytes(10_000, w);

            let mut ping_buf = [0u8; MAX_WIRE_FRAME_LEN];
            let ping_wire = core.encode_ping(10_050, &mut ping_buf).unwrap();
            let CompanionFrame::Ping(ping) = decode_companion_frame(ping_wire).unwrap() else {
                panic!("expected Ping");
            };
            let pong = PongFrame {
                ping_seq: ping.ping_seq,
                t1_companion_tx_us: ping.t1_companion_tx_us,
                t2_mcu_rx_us: 100_100,
                t3_mcu_tx_us: 100_120,
            };
            let w = encode_mcu_frame(&McuFrame::Pong(pong), &mut buf).unwrap();
            let _ = core.ingest_rx_bytes(10_200, w);

            assert_eq!(core.snapshot(10_200).state, LinkHealthState::Healthy);
            assert_eq!(core.snapshot(10_200).rx_frames_ok, 2);
            assert_eq!(
                core.next_stale_deadline_us(),
                Some(10_200 + COMPANION_TIMEOUT_US + 1)
            );
            (core, tap_rx)
        };

        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut cmd_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Pre-Hello ParamSnapshot never advances rx_frames_ok, last_rx_age_us, deadline,
        //    cache, tap, or command admission.
        {
            let mut core = CompanionTrunkCore::new(
                COMPANION_TIMEOUT_US,
                DEFAULT_MAX_RTT_US,
                DEFAULT_MAX_SLEW_US,
            );
            let (tap_tx, mut tap_rx) = broadcast::channel(16);
            core.set_tap(tap_tx);
            let snap = make_loaded(100, 1);
            let w = encode_mcu_frame(&McuFrame::ParamSnapshot(snap), &mut buf).unwrap();
            assert_eq!(core.ingest_rx_bytes(10_000, w), None);
            let h = core.snapshot(10_000);
            assert_eq!(h.rx_frames_ok, 0);
            assert_eq!(h.last_rx_age_us, None);
            assert_eq!(h.state, LinkHealthState::Connecting);
            assert_eq!(core.next_stale_deadline_us(), None);
            assert_eq!(core.observe_state(10_000).param_snapshot, None);
            assert!(tap_rx.try_recv().is_err());
            assert_eq!(
                core.encode_command_staged(
                    10_000,
                    10_000,
                    10_000,
                    CompanionMode::HoldPosition,
                    &mut cmd_buf,
                )
                .unwrap(),
                None
            );
        }

        // 2. Wrong-nonce FlashReadFailed snapshot at 200_000 us never refreshes RX accounting or
        //    stale deadline; at 210_201 us the link expires to Stale and suppresses commands.
        {
            let (mut core, mut tap_rx) = establish_locked_session();
            let wrong = ParamSnapshot {
                session_nonce: 200,
                param_status: ParamLoadStatus::FlashReadFailed,
                generation: 0,
                values: None,
            };
            let w = encode_mcu_frame(&McuFrame::ParamSnapshot(wrong), &mut buf).unwrap();
            assert_eq!(core.ingest_rx_bytes(200_000, w), None);

            let h_mid = core.snapshot(200_000);
            assert_eq!(h_mid.rx_frames_ok, 2);
            assert_eq!(h_mid.last_rx_age_us, Some(200_000 - 10_200));
            assert_eq!(
                core.next_stale_deadline_us(),
                Some(10_200 + COMPANION_TIMEOUT_US + 1)
            );
            assert_eq!(core.observe_state(200_000).param_snapshot, None);
            assert!(tap_rx.try_recv().is_err());

            let past_deadline = 10_200 + COMPANION_TIMEOUT_US + 1;
            let h_stale = core.snapshot(past_deadline);
            assert_eq!(h_stale.state, LinkHealthState::Stale);
            assert_eq!(h_stale.rx_frames_ok, 2);
            assert_eq!(
                core.encode_command_staged(
                    past_deadline,
                    past_deadline,
                    past_deadline,
                    CompanionMode::HoldPosition,
                    &mut cmd_buf,
                )
                .unwrap(),
                None
            );
            assert_eq!(core.next_stale_deadline_us(), None);
            assert_eq!(core.observe_state(past_deadline).param_snapshot, None);
            assert!(tap_rx.try_recv().is_err());
        }

        // 3. Matching-nonce control at 200_000 us DOES count as valid RX, refreshes stale
        //    deadline, caches snapshot, emits tap, and keeps commands enabled at 210_201 us.
        {
            let (mut core, mut tap_rx) = establish_locked_session();
            let matching = make_loaded(100, 3);
            let w = encode_mcu_frame(&McuFrame::ParamSnapshot(matching), &mut buf).unwrap();
            assert_eq!(core.ingest_rx_bytes(200_000, w), None);

            let past_old_deadline = 10_200 + COMPANION_TIMEOUT_US + 1;
            let h = core.snapshot(past_old_deadline);
            assert_eq!(h.state, LinkHealthState::Healthy);
            assert_eq!(h.rx_frames_ok, 3);
            assert_eq!(h.last_rx_age_us, Some(past_old_deadline - 200_000));
            assert_eq!(
                core.next_stale_deadline_us(),
                Some(200_000 + COMPANION_TIMEOUT_US + 1)
            );
            assert_eq!(
                core.observe_state(past_old_deadline).param_snapshot,
                Some((matching, 200_000))
            );
            assert!(matches!(
                tap_rx.try_recv(),
                Ok(TrunkTapEvent::ParamSnapshot {
                    rx_companion_us: 200_000,
                    snapshot,
                    ..
                }) if snapshot == matching
            ));
            assert!(
                core.encode_command_staged(
                    past_old_deadline,
                    past_old_deadline,
                    past_old_deadline,
                    CompanionMode::HoldPosition,
                    &mut cmd_buf,
                )
                .unwrap()
                .is_some()
            );
        }

        // 4. Post-expiry snapshot (even carrying old nonce 100!) arrives at 210_201 us after
        //    silence: expire_if_stale clears peer_hello first, so the snapshot is ignored before
        //    RX accounting, leaving the session Stale with commands suppressed.
        {
            let (mut core, mut tap_rx) = establish_locked_session();
            let past_deadline = 10_200 + COMPANION_TIMEOUT_US + 1;
            let old_nonce_snap = make_loaded(100, 4);
            let w = encode_mcu_frame(&McuFrame::ParamSnapshot(old_nonce_snap), &mut buf).unwrap();
            assert_eq!(core.ingest_rx_bytes(past_deadline, w), None);

            let h = core.snapshot(past_deadline);
            assert_eq!(h.state, LinkHealthState::Stale);
            assert_eq!(h.rx_frames_ok, 2);
            assert_eq!(h.last_rx_age_us, Some(past_deadline - 10_200));
            assert_eq!(core.next_stale_deadline_us(), None);
            assert_eq!(core.observe_state(past_deadline).param_snapshot, None);
            assert!(tap_rx.try_recv().is_err());
            assert_eq!(
                core.encode_command_staged(
                    past_deadline,
                    past_deadline,
                    past_deadline,
                    CompanionMode::HoldPosition,
                    &mut cmd_buf,
                )
                .unwrap(),
                None
            );
        }
    }

    // spec: wire-link / Wire v8 read-only ParamSnapshot frame and McuTelemetry arm_blockers
    #[test]
    fn companion_trunk_core_reconfig_param_snapshot_never_pairs_stale_telemetry_and_preserves_periodic_refresh()
     {
        use bbwire::{ParamLoadStatus, ParamSnapshot, ParamSnapshotValues, PongFrame};

        let make_snap = |nonce: u32, domain_raw: u8, rc_policy: u8| ParamSnapshot {
            session_nonce: nonce,
            param_status: ParamLoadStatus::Loaded,
            generation: 1,
            values: Some(ParamSnapshotValues {
                gyro_bias_rad_s: [0.0; 3],
                accel_bias_m_s2: [0.0; 3],
                accel_scale: [1.0; 3],
                imu_rotation: 0,
                vehicle_domain: domain_raw,
                actuator_pwm_hz: if domain_raw == 1 || domain_raw == 2 {
                    50
                } else {
                    400
                },
                rc_receiver_mode: 2,
                rc_policy,
                trunk_baud: u8::from(domain_raw >= 3),
                gains: [
                    0.50, 0.35, 0.45, 0.52, 2.0, 0.2, 0.15, 4.5, 0.15, 0.25, 6.0, 2.0, 0.3, 0.25,
                    1.5, 4.0, 1.5, 0.35, 0.3, 0.2,
                ],
            }),
        };

        let mut core = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut ping_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut cmd_buf = [0u8; MAX_WIRE_FRAME_LEN];

        // Establish locked boot session with Hello(100) + Pong.
        let _ = core.ingest_rx_bytes(
            10_000,
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(100)), &mut buf).unwrap(),
        );
        let ping_wire = core.encode_ping(10_050, &mut ping_buf).unwrap();
        let CompanionFrame::Ping(ping) = decode_companion_frame(ping_wire).unwrap() else {
            panic!("expected Ping");
        };
        let _ = core.ingest_rx_bytes(
            10_200,
            encode_mcu_frame(
                &McuFrame::Pong(PongFrame {
                    ping_seq: ping.ping_seq,
                    t1_companion_tx_us: ping.t1_companion_tx_us,
                    t2_mcu_rx_us: 100_100,
                    t3_mcu_tx_us: 100_120,
                }),
                &mut buf,
            )
            .unwrap(),
        );

        // 1. Optional Rover snapshot + armed=false ready=0 telemetry pair cleanly.
        let snap_opt_rover = make_snap(100, 1, 1);
        let _ = core.ingest_rx_bytes(
            20_000,
            encode_mcu_frame(&McuFrame::ParamSnapshot(snap_opt_rover), &mut buf).unwrap(),
        );
        let mut telem_opt =
            sample_mcu_telemetry(504_000, ControlAuthority::CompanionAutonomous, 0, 0);
        telem_opt.domain = Some(VehicleDomain::Rover);
        telem_opt.armed = true;
        telem_opt.arm_blockers = 0;
        let _ = core.ingest_rx_bytes(
            24_000,
            encode_mcu_frame(&McuFrame::Telemetry(telem_opt), &mut buf).unwrap(),
        );
        let obs1 = core.observe_state(24_000);
        assert_eq!(obs1.param_snapshot, Some((snap_opt_rover, 20_000)));
        assert_eq!(obs1.telemetry, Some((telem_opt, 24_000)));
        assert!(obs1.telemetry_in_current_lock_session);
        let epoch_before = obs1.boot_session_epoch;
        let stop_seq_before = obs1.ark_stop_event_seq;

        // 2. Unchanged 1 Hz periodic refresh preserves observe_state().telemetry and lock session!
        let _ = core.ingest_rx_bytes(
            30_000,
            encode_mcu_frame(&McuFrame::ParamSnapshot(snap_opt_rover), &mut buf).unwrap(),
        );
        let obs_refresh = core.observe_state(30_000);
        assert_eq!(obs_refresh.param_snapshot, Some((snap_opt_rover, 30_000)));
        assert_eq!(obs_refresh.telemetry, Some((telem_opt, 24_000)));
        assert!(obs_refresh.telemetry_in_current_lock_session);

        // 3. Policy change (Optional -> Required): observe_state() withholds stale Optional
        //    telemetry until the first fresh post-change telemetry arrives, while preserving
        //    clock_sync, boot_session_epoch, command encoding, and armed->disarmed edge detection!
        let snap_req_rover = make_snap(100, 1, 0);
        let _ = core.ingest_rx_bytes(
            35_000,
            encode_mcu_frame(&McuFrame::ParamSnapshot(snap_req_rover), &mut buf).unwrap(),
        );
        let obs_between = core.observe_state(35_000);
        assert_eq!(obs_between.boot_session_epoch, epoch_before);
        assert_eq!(obs_between.param_snapshot, Some((snap_req_rover, 35_000)));
        assert_eq!(obs_between.telemetry, None);
        assert!(!obs_between.telemetry_in_current_lock_session);
        assert!(obs_between.health.clock_locked);
        assert!(
            core.encode_command_staged(
                35_000,
                35_000,
                35_000,
                CompanionMode::HoldPosition,
                &mut cmd_buf,
            )
            .unwrap()
            .is_some(),
            "existing control state must stay intact across ParamSnapshot reconfiguration"
        );

        let mut telem_req =
            sample_mcu_telemetry(508_000, ControlAuthority::CompanionAutonomous, 0, 0);
        telem_req.domain = Some(VehicleDomain::Rover);
        telem_req.armed = false;
        telem_req.arm_blockers = bbwire::ARM_BLOCKER_RC_LINK_LOST;
        let _ = core.ingest_rx_bytes(
            38_000,
            encode_mcu_frame(&McuFrame::Telemetry(telem_req), &mut buf).unwrap(),
        );
        let obs_after_req = core.observe_state(38_000);
        assert_eq!(obs_after_req.param_snapshot, Some((snap_req_rover, 35_000)));
        assert_eq!(obs_after_req.telemetry, Some((telem_req, 38_000)));
        assert!(obs_after_req.telemetry_in_current_lock_session);
        assert_eq!(
            obs_after_req.ark_stop_event_seq,
            stop_seq_before.wrapping_add(1),
            "armed -> disarmed edge must still fire on first post-change telemetry"
        );

        // 4. Domain change (Rover -> Biped): a mismatched Rover telemetry arriving after
        //    ParamSnapshot(Biped) is NOT paired in observe_state(); only the first matching
        //    Biped telemetry pairs with ParamSnapshot(Biped).
        let snap_req_biped = make_snap(100, 3, 0);
        let _ = core.ingest_rx_bytes(
            40_000,
            encode_mcu_frame(&McuFrame::ParamSnapshot(snap_req_biped), &mut buf).unwrap(),
        );
        assert_eq!(core.observe_state(40_000).telemetry, None);

        let mut stale_rover = sample_mcu_telemetry(512_000, ControlAuthority::McuFailsafe, 0, 0);
        stale_rover.domain = Some(VehicleDomain::Rover);
        let _ = core.ingest_rx_bytes(
            42_000,
            encode_mcu_frame(&McuFrame::Telemetry(stale_rover), &mut buf).unwrap(),
        );
        assert_eq!(
            core.observe_state(42_000).telemetry,
            None,
            "mismatched Rover telemetry must never pair with Biped ParamSnapshot"
        );

        let mut fresh_biped = sample_mcu_telemetry(516_000, ControlAuthority::McuFailsafe, 0, 0);
        fresh_biped.domain = Some(VehicleDomain::Biped);
        fresh_biped.arm_blockers =
            bbwire::ARM_BLOCKER_RC_LINK_LOST | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY;
        let _ = core.ingest_rx_bytes(
            44_000,
            encode_mcu_frame(&McuFrame::Telemetry(fresh_biped), &mut buf).unwrap(),
        );
        let obs_biped = core.observe_state(44_000);
        assert_eq!(obs_biped.param_snapshot, Some((snap_req_biped, 40_000)));
        assert_eq!(obs_biped.telemetry, Some((fresh_biped, 44_000)));

        // 5. First-ever ParamSnapshot after pre-cached telemetry:
        //    (a) Matching (Loaded, Rover) preserves observe_state().telemetry;
        //    (b) Mismatched domain (Rover vs Biped) or status (Loaded vs CorruptUnrecovered)
        //        withholds the mismatched telemetry until a matching sample arrives.
        let mut core_match = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let _ = core_match.ingest_rx_bytes(
            10_000,
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(200)), &mut buf).unwrap(),
        );
        let _ = core_match.ingest_rx_bytes(
            12_000,
            encode_mcu_frame(&McuFrame::Telemetry(stale_rover), &mut buf).unwrap(),
        );
        let snap2_rover = make_snap(200, 1, 0);
        let _ = core_match.ingest_rx_bytes(
            14_000,
            encode_mcu_frame(&McuFrame::ParamSnapshot(snap2_rover), &mut buf).unwrap(),
        );
        assert_eq!(
            core_match.observe_state(14_000).param_snapshot,
            Some((snap2_rover, 14_000))
        );
        assert_eq!(
            core_match.observe_state(14_000).telemetry,
            Some((stale_rover, 12_000)),
            "matching first-ever ParamSnapshot must preserve pre-cached telemetry"
        );

        let mut core2 = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let _ = core2.ingest_rx_bytes(
            10_000,
            encode_mcu_frame(&McuFrame::Hello(HelloFrame::current(200)), &mut buf).unwrap(),
        );
        let _ = core2.ingest_rx_bytes(
            12_000,
            encode_mcu_frame(&McuFrame::Telemetry(stale_rover), &mut buf).unwrap(),
        );
        assert_eq!(
            core2.observe_state(12_000).telemetry,
            Some((stale_rover, 12_000))
        );
        let snap2_biped = make_snap(200, 3, 0);
        let _ = core2.ingest_rx_bytes(
            14_000,
            encode_mcu_frame(&McuFrame::ParamSnapshot(snap2_biped), &mut buf).unwrap(),
        );
        assert_eq!(
            core2.observe_state(14_000).param_snapshot,
            Some((snap2_biped, 14_000))
        );
        assert_eq!(core2.observe_state(14_000).telemetry, None);
    }
}
