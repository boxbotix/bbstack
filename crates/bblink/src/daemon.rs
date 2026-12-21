// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Async `0600` Unix stream IPC servers (`--ground-ipc`, `--vehicle-ipc`, off by default) and
//! authenticated UDP Wi-Fi / 925 MHz HaLow ground/vehicle daemons (`#168`).
//!
//! // shortcut: Gate-1 `bblink` runs clean-room authenticated UDP Wi-Fi/HaLow links without `RNodeInterface` LoRa serial or `Reticulum-rs` wire announce/path-table interop, upgrade in Phase 4 when physical RNode serial or external RNS nodes join.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{UdpSocket, UnixListener, UnixStream};
use tokio::sync::{Mutex, watch};
use tokio::task::JoinHandle;

use crate::fragment::CopReassembler;
use crate::ipc::{
    COP_LINK_STATE_KEY, IPC_HANDSHAKE_TIMEOUT_MS, IPC_HEADER_LEN, IpcFrame, IpcFrameError,
    IpcLinkTier, IpcRole, RedactedSigningKey, decode_header, decode_ipc_payload, encode_ipc_frame,
    random_nonce32, sign_client_auth, sign_server_challenge, validate_uxs_mavlink_v2,
    verify_client_auth, verify_server_challenge,
};
use crate::rf::{
    RF_COMPLETE_DATAGRAM_OVERHEAD, RF_MAX_DATAGRAM_LEN, RfPeerSession, TrafficClass, UxsRfMsg,
    decode_rf_envelope, encode_rf_envelope,
};
use crate::scheduler::{GroundScheduler, RadioAdmission, RouteTable, ScheduledRfTx, VehicleRoute};

/// Monotonic clock helper returning microseconds since `origin` plus an optional constant offset
/// (used in tests to verify independent host clock origins across ground and vehicle nodes).
#[derive(Debug, Clone, Copy)]
pub struct MonotonicClock {
    origin: Instant,
    offset_us: u64,
}

impl MonotonicClock {
    #[must_use]
    pub fn now_origin() -> Self {
        Self {
            origin: Instant::now(),
            offset_us: 0,
        }
    }

    #[must_use]
    pub fn with_offset_us(offset_us: u64) -> Self {
        Self {
            origin: Instant::now(),
            offset_us,
        }
    }

    #[must_use]
    pub const fn with_origin_and_offset_us(origin: Instant, offset_us: u64) -> Self {
        Self { origin, offset_us }
    }

    #[must_use]
    pub fn now_us(&self) -> u64 {
        let elapsed = u64::try_from(self.origin.elapsed().as_micros()).unwrap_or(u64::MAX);
        self.offset_us.saturating_add(elapsed)
    }
}

/// Writes one encoded IPC frame atomically to `stream`.
pub async fn write_ipc_frame<W>(stream: &mut W, frame: &IpcFrame) -> std::io::Result<()>
where
    W: AsyncWriteExt + Unpin,
{
    let bytes = encode_ipc_frame(frame)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidInput, e.to_string()))?;
    stream.write_all(&bytes).await?;
    stream.flush().await
}

/// Reads and structurally validates one IPC frame for `receiver_role`.
pub async fn read_ipc_frame<R>(
    stream: &mut R,
    receiver_role: IpcRole,
) -> Result<IpcFrame, std::io::Error>
where
    R: AsyncReadExt + Unpin,
{
    let mut hdr_buf = [0u8; IPC_HEADER_LEN];
    stream.read_exact(&mut hdr_buf).await?;
    let hdr = decode_header(&hdr_buf)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))?;
    let mut payload = vec![0u8; usize::from(hdr.payload_len)];
    if !payload.is_empty() {
        stream.read_exact(&mut payload).await?;
    }
    decode_ipc_payload(receiver_role, hdr, &payload)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))
}

/// Executes the server side of `#128`'s two-sided `Ed25519` handshake within `2_000 ms`.
pub async fn server_handshake<S>(
    stream: &mut S,
    receiver_role: IpcRole,
    server_key: &RedactedSigningKey,
    authorized_client_pubkey: &[u8; 32],
) -> Result<(), std::io::Error>
where
    S: AsyncReadExt + AsyncWriteExt + Unpin,
{
    let timeout = Duration::from_millis(IPC_HANDSHAKE_TIMEOUT_MS);
    tokio::time::timeout(timeout, async {
        let frame = read_ipc_frame(stream, receiver_role).await?;
        let IpcFrame::Hello {
            client_pubkey,
            client_nonce,
        } = frame
        else {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "premature frame before Hello",
            ));
        };
        if &client_pubkey != authorized_client_pubkey {
            return Err(std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "unauthorized client pubkey",
            ));
        }
        let server_nonce = random_nonce32().map_err(std::io::Error::other)?;
        let server_pubkey = server_key.verifying_key_bytes();
        let server_sig = sign_server_challenge(
            server_key.inner(),
            &client_nonce,
            &server_nonce,
            &client_pubkey,
        );
        write_ipc_frame(
            stream,
            &IpcFrame::Challenge {
                server_pubkey,
                server_nonce,
                server_sig,
            },
        )
        .await?;

        let auth = read_ipc_frame(stream, receiver_role).await?;
        let IpcFrame::Auth { client_sig } = auth else {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "premature frame before Auth",
            ));
        };
        if !verify_client_auth(
            authorized_client_pubkey,
            &client_pubkey,
            &server_nonce,
            &client_nonce,
            &server_pubkey,
            &client_sig,
        ) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "client Ed25519 signature invalid",
            ));
        }
        write_ipc_frame(stream, &IpcFrame::Ready).await?;
        Ok(())
    })
    .await
    .map_err(|_| std::io::Error::new(std::io::ErrorKind::TimedOut, "IPC handshake timed out"))?
}

/// Executes the client side of `#128`'s two-sided `Ed25519` handshake within `2_000 ms`.
pub async fn client_handshake<S>(
    stream: &mut S,
    receiver_role: IpcRole,
    client_key: &RedactedSigningKey,
    expected_server_pubkey: &[u8; 32],
) -> Result<(), std::io::Error>
where
    S: AsyncReadExt + AsyncWriteExt + Unpin,
{
    let timeout = Duration::from_millis(IPC_HANDSHAKE_TIMEOUT_MS);
    tokio::time::timeout(timeout, async {
        let client_nonce = random_nonce32().map_err(std::io::Error::other)?;
        let client_pubkey = client_key.verifying_key_bytes();
        write_ipc_frame(
            stream,
            &IpcFrame::Hello {
                client_pubkey,
                client_nonce,
            },
        )
        .await?;

        let frame = read_ipc_frame(stream, receiver_role).await?;
        let IpcFrame::Challenge {
            server_pubkey,
            server_nonce,
            server_sig,
        } = frame
        else {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "expected Challenge",
            ));
        };
        if !verify_server_challenge(
            expected_server_pubkey,
            &server_pubkey,
            &client_nonce,
            &server_nonce,
            &client_pubkey,
            &server_sig,
        ) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "server Ed25519 challenge invalid",
            ));
        }
        let client_sig = sign_client_auth(
            client_key.inner(),
            &server_nonce,
            &client_nonce,
            &server_pubkey,
        );
        write_ipc_frame(stream, &IpcFrame::Auth { client_sig }).await?;

        let ready = read_ipc_frame(stream, receiver_role).await?;
        if !matches!(ready, IpcFrame::Ready) {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "expected Ready",
            ));
        }
        Ok(())
    })
    .await
    .map_err(|_| std::io::Error::new(std::io::ErrorKind::TimedOut, "IPC handshake timed out"))?
}

/// Binds a Unix domain stream listener with strict `0600` file permissions.
pub fn bind_unix_0600(path: &Path) -> std::io::Result<UnixListener> {
    if path.exists() {
        let _ = std::fs::remove_file(path);
    }
    let listener = UnixListener::bind(path)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))?;
    }
    Ok(listener)
}

/// Static remote RF peer entry (`dest_hash`, `Ed25519` public key, and UDP socket address).
#[derive(Debug, Clone)]
pub struct RfPeerConfig {
    pub dest_hash: [u8; 16],
    pub pubkey: [u8; 32],
    pub udp_addr: SocketAddr,
}

/// Configuration for a ground `bblink` node serving optional `--ground-ipc <path>`.
#[derive(Debug, Clone)]
pub struct GroundDaemonConfig {
    pub local_dest_hash: [u8; 16],
    pub local_key: RedactedSigningKey,
    pub udp_bind: SocketAddr,
    pub ground_ipc_path: Option<PathBuf>,
    pub authorized_bbops_pubkey: Option<[u8; 32]>,
    pub vehicles: Vec<VehicleRoute>,
    pub cop_peers: Vec<[u8; 16]>,
    pub rf_peers: Vec<RfPeerConfig>,
    pub initial_cop_tier: IpcLinkTier,
    pub initial_vehicle_tiers: HashMap<u8, IpcLinkTier>,
    pub clock: MonotonicClock,
    /// Optional artificial post-signing RF transmit delay (`0` in production; used in tests to
    /// inject post-signing flight delay across independent clock origins).
    pub test_tx_delay_ms: u64,
}

/// Running ground `bblink` daemon handle.
pub struct GroundDaemonHandle {
    udp_addr: SocketAddr,
    stop: watch::Sender<bool>,
    task: JoinHandle<()>,
    ipc_path: Option<PathBuf>,
}

impl GroundDaemonHandle {
    #[must_use]
    pub const fn udp_addr(&self) -> SocketAddr {
        self.udp_addr
    }

    pub async fn stop(self) {
        let _ = self.stop.send(true);
        let _ = self.task.await;
        if let Some(path) = self.ipc_path {
            let _ = std::fs::remove_file(path);
        }
    }
}

/// Starts a ground `bblink` node. When `ground_ipc_path` is `None`, opens ZERO Unix sockets.
pub async fn start_ground_daemon(cfg: GroundDaemonConfig) -> Result<GroundDaemonHandle, String> {
    let routes = RouteTable::new(&cfg.vehicles, &cfg.cop_peers)?;
    if cfg.ground_ipc_path.is_some() != cfg.authorized_bbops_pubkey.is_some() {
        return Err("ground_ipc_path and authorized_bbops_pubkey must be paired".to_string());
    }
    let udp = Arc::new(
        UdpSocket::bind(cfg.udp_bind)
            .await
            .map_err(|e| format!("ground UDP bind {}: {e}", cfg.udp_bind))?,
    );
    let udp_addr = udp.local_addr().map_err(|e| e.to_string())?;
    let ipc_listener = match &cfg.ground_ipc_path {
        Some(path) => Some(
            bind_unix_0600(path).map_err(|e| format!("ground IPC bind {}: {e}", path.display()))?,
        ),
        None => None,
    };

    let now_us = cfg.clock.now_us();
    let scheduler = Arc::new(Mutex::new(GroundScheduler::new(
        routes,
        cfg.initial_cop_tier,
        &cfg.initial_vehicle_tiers,
        now_us,
    )));
    let mut peer_map = HashMap::new();
    let mut sessions = HashMap::new();
    for peer in &cfg.rf_peers {
        peer_map.insert(peer.dest_hash, peer.clone());
        sessions.insert(
            peer.dest_hash,
            RfPeerSession::new(cfg.local_dest_hash, peer.dest_hash),
        );
    }
    let peer_map = Arc::new(peer_map);
    let sessions = Arc::new(Mutex::new(sessions));
    let reassembler = Arc::new(Mutex::new(CopReassembler::new()));
    let (ipc_tx, mut ipc_rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
    let (stop, mut stop_rx) = watch::channel(false);

    // Spawn optional UDS server task (single active authenticated client at a time).
    let active_client_tx = Arc::new(Mutex::new(None::<tokio::sync::mpsc::Sender<IpcFrame>>));
    let uds_task =
        if let (Some(listener), Some(client_pub)) = (ipc_listener, cfg.authorized_bbops_pubkey) {
            let server_key = cfg.local_key.clone();
            let sched = Arc::clone(&scheduler);
            let client_out_slot = Arc::clone(&active_client_tx);
            let clock = cfg.clock;
            let mut uds_stop = stop.subscribe();
            Some(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = uds_stop.changed() => break,
                        accept = listener.accept() => {
                            let Ok((mut stream, _)) = accept else { continue };
                            if server_handshake(
                                &mut stream,
                                IpcRole::GroundServer,
                                &server_key,
                                &client_pub,
                            )
                            .await
                            .is_err()
                            {
                                continue;
                            }
                            let snapshot = sched.lock().await.initial_link_state_snapshot();
                            let mut ok = true;
                            for frame in snapshot {
                                if write_ipc_frame(&mut stream, &frame).await.is_err() {
                                    ok = false;
                                    break;
                                }
                            }
                            if !ok {
                                continue;
                            }
                            let (tx, mut rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
                            *client_out_slot.lock().await = Some(tx.clone());
                            let (mut reader, mut writer) = stream.into_split();
                            let writer_task = tokio::spawn(async move {
                                while let Some(f) = rx.recv().await {
                                    if write_ipc_frame(&mut writer, &f).await.is_err() {
                                        break;
                                    }
                                }
                            });
                            loop {
                                tokio::select! {
                                    _ = uds_stop.changed() => break,
                                    res = read_ipc_frame(&mut reader, IpcRole::GroundServer) => {
                                        let Ok(frame) = res else { break };
                                        let read_us = clock.now_us();
                                        let reject = match frame {
                                            IpcFrame::TeleopVelocity {
                                                sysid,
                                                created_mono_us,
                                                deadline_mono_us,
                                                frame,
                                                vx_m_s,
                                                vy_m_s,
                                                vz_m_s,
                                                yaw_rate_rad_s,
                                            } => sched.lock().await.enqueue_velocity(
                                                sysid,
                                                created_mono_us,
                                                deadline_mono_us,
                                                frame,
                                                vx_m_s,
                                                vy_m_s,
                                                vz_m_s,
                                                yaw_rate_rad_s,
                                                read_us,
                                            ).err(),
                                            IpcFrame::SupervisoryCmd {
                                                sysid,
                                                created_mono_us,
                                                deadline_mono_us,
                                                raw_cmd,
                                                param,
                                            } => sched.lock().await.enqueue_supervisory(
                                                sysid,
                                                created_mono_us,
                                                deadline_mono_us,
                                                raw_cmd,
                                                param,
                                                read_us,
                                            ).err(),
                                            IpcFrame::CopEnvelope {
                                                priority,
                                                peer_dest_hash,
                                                payload,
                                            } => {
                                                // Drain and drop excess/suppressed bulk immediately without blocking P0.
                                                sched.lock().await.enqueue_cop(
                                                    priority,
                                                    peer_dest_hash,
                                                    payload,
                                                    read_us,
                                                );
                                                None
                                            }
                                            _ => break,
                                        };
                                        if let Some(rej) = reject {
                                            let _ = tx.try_send(*rej);
                                        }
                                    }
                                }
                            }
                            *client_out_slot.lock().await = None;
                            writer_task.abort();
                        }
                    }
                }
            }))
        } else {
            None
        };

    // Main ground RF UDP + scheduler pump task.
    let task = tokio::spawn(async move {
        let mut buf = [0u8; 2048];
        let mut pump = tokio::time::interval(Duration::from_millis(5));
        pump.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        let test_delay = Duration::from_millis(cfg.test_tx_delay_ms);

        loop {
            tokio::select! {
                _ = stop_rx.changed() => break,
                Some(fwd) = ipc_rx.recv() => {
                    if let Some(tx) = active_client_tx.lock().await.as_ref() {
                        let _ = tx.try_send(fwd);
                    }
                }
                recv = udp.recv_from(&mut buf) => {
                    let Ok((n, _src)) = recv else { continue };
                    let rx_us = cfg.clock.now_us();
                    let Ok(env) = decode_rf_envelope(&buf[..n], |sender| {
                        peer_map.get(sender).map(|p| p.pubkey)
                    }) else {
                        continue;
                    };
                    if env.target_dest_hash != cfg.local_dest_hash {
                        continue;
                    }
                    match env.traffic_class {
                        TrafficClass::LinkCtrl => {
                            let reply = {
                                let mut map = sessions.lock().await;
                                if let Some(sess) = map.get_mut(&env.sender_dest_hash) {
                                    match sess.handle_link_ctrl(&env, rx_us, None) {
                                        Ok(outcome) => {
                                            if outcome.session_committed {
                                                reassembler.lock().await.invalidate_sender(&env.sender_dest_hash);
                                            }
                                            outcome.reply
                                        }
                                        Err(_) => None,
                                    }
                                } else {
                                    None
                                }
                            };
                            if let (Some(rep), Some(peer)) = (reply, peer_map.get(&env.sender_dest_hash))
                                && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &rep)
                            {
                                let _ = udp.send_to(&bytes, peer.udp_addr).await;
                            }
                        }
                        TrafficClass::UxsC2 => {
                            let accepted = {
                                let mut map = sessions.lock().await;
                                map.get_mut(&env.sender_dest_hash)
                                    .is_some_and(|s| s.accept_data_envelope(&env))
                            };
                            if !accepted {
                                continue;
                            }
                            if let Ok(UxsRfMsg::UxsTelemetry { sysid, mavlink_frame }) =
                                UxsRfMsg::decode(&env.inner_payload)
                            {
                                let route_ok = scheduler
                                    .lock()
                                    .await
                                    .routes()
                                    .sysid_for_dest(&env.sender_dest_hash)
                                    == Some(sysid);
                                if route_ok && validate_uxs_mavlink_v2(&mavlink_frame, sysid) {
                                    let _ = ipc_tx.try_send(IpcFrame::UxsTelemetry {
                                        sysid,
                                        mavlink_frame,
                                    });
                                }
                            }
                        }
                        TrafficClass::CopSync => {
                            let accepted = {
                                let mut map = sessions.lock().await;
                                map.get_mut(&env.sender_dest_hash)
                                    .is_some_and(|s| s.accept_data_envelope(&env))
                            };
                            if !accepted {
                                continue;
                            }
                            if let Ok(Some(done)) = reassembler.lock().await.ingest(
                                env.sender_dest_hash,
                                &env.inner_payload,
                                rx_us,
                            ) {
                                let _ = ipc_tx.try_send(IpcFrame::CopEnvelope {
                                    priority: done.priority,
                                    peer_dest_hash: done.sender,
                                    payload: done.payload,
                                });
                            }
                        }
                    }
                }
                _ = pump.tick() => {
                    let tx_us = cfg.clock.now_us();
                    // Nominal HaLow reservation: reserve next 30 Hz (33 ms) P0 slot.
                    let admission = RadioAdmission {
                        t_next_p0_us: Some(tx_us.saturating_add(33_333)),
                        bitrate_bps: Some(2_000_000),
                        per_packet_overhead_us: Some(500),
                    };
                    loop {
                        let next = scheduler.lock().await.pop_next_tx(
                            tx_us,
                            admission,
                            RF_COMPLETE_DATAGRAM_OVERHEAD,
                        );
                        let Some(item) = next else { break };
                        let (target, class, inner) = match item {
                            ScheduledRfTx::UxsVelocity { dest_hash, payload, .. } => {
                                (dest_hash, TrafficClass::UxsC2, payload.to_vec())
                            }
                            ScheduledRfTx::UxsSupervisory { dest_hash, payload, .. } => {
                                (dest_hash, TrafficClass::UxsC2, payload.to_vec())
                            }
                            ScheduledRfTx::CopFrame { peer_dest_hash, payload, .. } => {
                                (peer_dest_hash, TrafficClass::CopSync, payload)
                            }
                        };
                        let env = {
                            let mut map = sessions.lock().await;
                            map.get_mut(&target)
                                .and_then(|s| s.build_active_envelope(class, tx_us, inner))
                        };
                        if let (Some(env), Some(peer)) = (env, peer_map.get(&target))
                            && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &env)
                        {
                            if test_delay.is_zero() {
                                let _ = udp.send_to(&bytes, peer.udp_addr).await;
                            } else {
                                let udp_clone = Arc::clone(&udp);
                                let addr = peer.udp_addr;
                                tokio::spawn(async move {
                                    tokio::time::sleep(test_delay).await;
                                    let _ = udp_clone.send_to(&bytes, addr).await;
                                });
                            }
                        }
                    }
                }
            }
        }
        if let Some(t) = uds_task {
            t.abort();
        }
    });

    Ok(GroundDaemonHandle {
        udp_addr,
        stop,
        task,
        ipc_path: cfg.ground_ipc_path,
    })
}

/// Configuration for a vehicle `bblink` node serving optional `--vehicle-ipc <path>` to `bbnav`.
#[derive(Debug, Clone)]
pub struct VehicleDaemonConfig {
    pub vehicle_route: VehicleRoute,
    pub local_key: RedactedSigningKey,
    pub udp_bind: SocketAddr,
    pub ground_peer: RfPeerConfig,
    pub vehicle_ipc_path: Option<PathBuf>,
    pub authorized_bbnav_pubkey: Option<[u8; 32]>,
    pub initial_link_tier: IpcLinkTier,
    pub clock: MonotonicClock,
}

/// Running vehicle `bblink` daemon handle.
pub struct VehicleDaemonHandle {
    udp_addr: SocketAddr,
    stop: watch::Sender<bool>,
    task: JoinHandle<()>,
    ipc_path: Option<PathBuf>,
    tier_tx: watch::Sender<IpcLinkTier>,
    clock_locked_rx: watch::Receiver<bool>,
}

impl VehicleDaemonHandle {
    #[must_use]
    pub const fn udp_addr(&self) -> SocketAddr {
        self.udp_addr
    }

    pub fn set_link_tier(&self, tier: IpcLinkTier) {
        let _ = self.tier_tx.send(tier);
    }

    #[must_use]
    pub fn is_clock_locked(&self) -> bool {
        *self.clock_locked_rx.borrow()
    }

    pub async fn wait_clock_locked(&mut self, timeout: Duration) -> bool {
        if *self.clock_locked_rx.borrow() {
            return true;
        }
        tokio::time::timeout(timeout, async {
            while self.clock_locked_rx.changed().await.is_ok() {
                if *self.clock_locked_rx.borrow() {
                    return true;
                }
            }
            false
        })
        .await
        .unwrap_or(false)
    }

    pub async fn stop(self) {
        let _ = self.stop.send(true);
        let _ = self.task.await;
        if let Some(path) = self.ipc_path {
            let _ = std::fs::remove_file(path);
        }
    }
}

/// Starts a vehicle `bblink` node bridging authenticated UDP RF (`ground_peer`) and vehicle-local
/// `0600` UDS (`--vehicle-ipc` -> `bbnav`: `bblink` sends `LinkState` & bounded commands to `bbnav`,
/// `bbnav` returns `0xB1` `UxsTelemetry` & `CmdReject`).
pub async fn start_vehicle_daemon(cfg: VehicleDaemonConfig) -> Result<VehicleDaemonHandle, String> {
    if cfg.vehicle_route.sysid == 0 || cfg.vehicle_route.sysid == u8::MAX {
        return Err("vehicle sysid must be in 1..=254".to_string());
    }
    if cfg.vehicle_route.dest_hash == COP_LINK_STATE_KEY {
        return Err("vehicle dest_hash must be non-zero".to_string());
    }
    if cfg.vehicle_ipc_path.is_some() != cfg.authorized_bbnav_pubkey.is_some() {
        return Err("vehicle_ipc_path and authorized_bbnav_pubkey must be paired".to_string());
    }
    let udp = Arc::new(
        UdpSocket::bind(cfg.udp_bind)
            .await
            .map_err(|e| format!("vehicle UDP bind {}: {e}", cfg.udp_bind))?,
    );
    let udp_addr = udp.local_addr().map_err(|e| e.to_string())?;
    let ipc_listener = match &cfg.vehicle_ipc_path {
        Some(path) => Some(
            bind_unix_0600(path)
                .map_err(|e| format!("vehicle IPC bind {}: {e}", path.display()))?,
        ),
        None => None,
    };

    let (tier_tx, mut tier_rx) = watch::channel(cfg.initial_link_tier);
    let (clock_locked_tx, clock_locked_rx) = watch::channel(false);
    let (stop, mut stop_rx) = watch::channel(false);
    let (from_bbnav_tx, mut from_bbnav_rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
    let active_bbnav_tx = Arc::new(Mutex::new(None::<tokio::sync::mpsc::Sender<IpcFrame>>));

    let uds_task =
        if let (Some(listener), Some(bbnav_pub)) = (ipc_listener, cfg.authorized_bbnav_pubkey) {
            let server_key = cfg.local_key.clone();
            let route = cfg.vehicle_route;
            let out_slot = Arc::clone(&active_bbnav_tx);
            let tier_watch = tier_rx.clone();
            let mut uds_stop = stop.subscribe();
            Some(tokio::spawn(async move {
                loop {
                    tokio::select! {
                        _ = uds_stop.changed() => break,
                        accept = listener.accept() => {
                            let Ok((mut stream, _)) = accept else { continue };
                            if server_handshake(
                                &mut stream,
                                IpcRole::VehicleServer,
                                &server_key,
                                &bbnav_pub,
                            )
                            .await
                            .is_err()
                            {
                                continue;
                            }
                            let tier = *tier_watch.borrow();
                            let initial_frames = [
                                IpcFrame::LinkState {
                                    dest_hash: COP_LINK_STATE_KEY,
                                    link_tier: tier,
                                    pli_suppressed: tier.pli_suppressed(),
                                    max_cop_payload: tier.max_cop_payload(),
                                    cop_budget_bps: 0,
                                },
                                IpcFrame::LinkState {
                                    dest_hash: route.dest_hash,
                                    link_tier: tier,
                                    pli_suppressed: false,
                                    max_cop_payload: 0,
                                    cop_budget_bps: 0,
                                },
                            ];
                            let mut ok = true;
                            for f in initial_frames {
                                if write_ipc_frame(&mut stream, &f).await.is_err() {
                                    ok = false;
                                    break;
                                }
                            }
                            if !ok {
                                continue;
                            }
                            let (tx, mut rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
                            *out_slot.lock().await = Some(tx);
                            let (mut reader, mut writer) = stream.into_split();
                            let writer_task = tokio::spawn(async move {
                                while let Some(f) = rx.recv().await {
                                    if write_ipc_frame(&mut writer, &f).await.is_err() {
                                        break;
                                    }
                                }
                            });
                            loop {
                                tokio::select! {
                                    _ = uds_stop.changed() => break,
                                    res = read_ipc_frame(&mut reader, IpcRole::VehicleServer) => {
                                        let Ok(frame) = res else { break };
                                        let _ = from_bbnav_tx.try_send(frame);
                                    }
                                }
                            }
                            *out_slot.lock().await = None;
                            writer_task.abort();
                        }
                    }
                }
            }))
        } else {
            None
        };

    let task = tokio::spawn(async move {
        let mut session =
            RfPeerSession::new(cfg.vehicle_route.dest_hash, cfg.ground_peer.dest_hash);
        let mut reassembler = CopReassembler::new();
        let mut buf = [0u8; RF_MAX_DATAGRAM_LEN + 64];
        let mut ctrl_tick = tokio::time::interval(Duration::from_millis(25));
        ctrl_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

        // Kick off 3-way authenticated session handshake immediately.
        if let Ok(hello) = session.start_handshake(cfg.clock.now_us())
            && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &hello)
        {
            let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
        }

        loop {
            tokio::select! {
                _ = stop_rx.changed() => break,
                Ok(()) = tier_rx.changed() => {
                    let tier = *tier_rx.borrow_and_update();
                    if let Some(tx) = active_bbnav_tx.lock().await.as_ref() {
                        let _ = tx.try_send(IpcFrame::LinkState {
                            dest_hash: COP_LINK_STATE_KEY,
                            link_tier: tier,
                            pli_suppressed: tier.pli_suppressed(),
                            max_cop_payload: tier.max_cop_payload(),
                            cop_budget_bps: 0,
                        });
                        let _ = tx.try_send(IpcFrame::LinkState {
                            dest_hash: cfg.vehicle_route.dest_hash,
                            link_tier: tier,
                            pli_suppressed: false,
                            max_cop_payload: 0,
                            cop_budget_bps: 0,
                        });
                    }
                }
                Some(ipc_in) = from_bbnav_rx.recv() => {
                    if let IpcFrame::UxsTelemetry { sysid, mavlink_frame } = ipc_in
                        && sysid == cfg.vehicle_route.sysid
                        && let Ok(inner) = UxsRfMsg::encode_telemetry(sysid, &mavlink_frame)
                        && let Some(env) = session.build_active_envelope(
                            TrafficClass::UxsC2,
                            cfg.clock.now_us(),
                            inner,
                        )
                        && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &env)
                    {
                        let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                    }
                }
                recv = udp.recv_from(&mut buf) => {
                    let Ok((n, _src)) = recv else { continue };
                    let rx_v = cfg.clock.now_us();
                    let Ok(env) = decode_rf_envelope(&buf[..n], |sender| {
                        (*sender == cfg.ground_peer.dest_hash).then_some(cfg.ground_peer.pubkey)
                    }) else {
                        continue;
                    };
                    if env.target_dest_hash != cfg.vehicle_route.dest_hash {
                        continue;
                    }
                    match env.traffic_class {
                        TrafficClass::LinkCtrl => {
                            if let Ok(outcome) = session.handle_link_ctrl(&env, rx_v, None) {
                                if outcome.session_committed {
                                    reassembler.invalidate_sender(&env.sender_dest_hash);
                                    let _ = clock_locked_tx.send(false);
                                }
                                if let Some(rep) = outcome.reply
                                    && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &rep)
                                {
                                    let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                                }
                                if outcome.session_committed
                                    && let Some(ping) = session.build_link_ping(rx_v)
                                    && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &ping)
                                {
                                    let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                                }
                                if outcome.clock_updated {
                                    let _ = clock_locked_tx.send(session.clock.is_locked_at(rx_v));
                                }
                            }
                        }
                        TrafficClass::UxsC2 => {
                            if !session.accept_data_envelope(&env) {
                                continue;
                            }
                            let Ok(msg) = UxsRfMsg::decode(&env.inner_payload) else {
                                continue;
                            };
                            let tier = *tier_rx.borrow();
                            let forward = match msg {
                                UxsRfMsg::TeleopVelocity {
                                    remaining_ttl_ms,
                                    frame,
                                    vx_m_s,
                                    vy_m_s,
                                    vz_m_s,
                                    yaw_rate_rad_s,
                                } => {
                                    if tier != IpcLinkTier::MeshHighRate {
                                        None
                                    } else {
                                        session
                                            .clock
                                            .bound_command_deadline_v(
                                                env.tx_mono_us,
                                                remaining_ttl_ms,
                                                300,
                                                rx_v,
                                            )
                                            .map(|deadline_v| IpcFrame::TeleopVelocity {
                                                sysid: cfg.vehicle_route.sysid,
                                                created_mono_us: rx_v,
                                                deadline_mono_us: deadline_v,
                                                frame,
                                                vx_m_s,
                                                vy_m_s,
                                                vz_m_s,
                                                yaw_rate_rad_s,
                                            })
                                    }
                                }
                                UxsRfMsg::SupervisoryCmd {
                                    remaining_ttl_ms,
                                    raw_cmd,
                                    param,
                                } => {
                                    if tier == IpcLinkTier::Unavailable {
                                        None
                                    } else {
                                        session
                                            .clock
                                            .bound_command_deadline_v(
                                                env.tx_mono_us,
                                                remaining_ttl_ms,
                                                2_000,
                                                rx_v,
                                            )
                                            .map(|deadline_v| IpcFrame::SupervisoryCmd {
                                                sysid: cfg.vehicle_route.sysid,
                                                created_mono_us: rx_v,
                                                deadline_mono_us: deadline_v,
                                                raw_cmd,
                                                param,
                                            })
                                    }
                                }
                                UxsRfMsg::UxsTelemetry { .. } => None,
                            };
                            if let (Some(frame), Some(tx)) =
                                (forward, active_bbnav_tx.lock().await.as_ref())
                            {
                                let _ = tx.try_send(frame);
                            }
                        }
                        TrafficClass::CopSync => {
                            if !session.accept_data_envelope(&env) {
                                continue;
                            }
                            let _ = reassembler.ingest(
                                env.sender_dest_hash,
                                &env.inner_payload,
                                rx_v,
                            );
                        }
                    }
                }
                _ = ctrl_tick.tick() => {
                    let now_v = cfg.clock.now_us();
                    let _ = clock_locked_tx.send(session.clock.is_locked_at(now_v));
                    if session.active_session_id().is_none() {
                        if let Ok(hello) = session.start_handshake(now_v)
                            && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &hello)
                        {
                            let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                        }
                    } else if let Some(ping) = session.build_link_ping(now_v)
                        && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &ping)
                    {
                        let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                    }
                }
            }
        }
        if let Some(t) = uds_task {
            t.abort();
        }
    });

    Ok(VehicleDaemonHandle {
        udp_addr,
        stop,
        task,
        ipc_path: cfg.vehicle_ipc_path,
        tier_tx,
        clock_locked_rx,
    })
}

/// Connects a local client Unix stream and completes `#128`'s two-sided `Ed25519` handshake.
pub async fn connect_ipc_client(
    path: &Path,
    receiver_role: IpcRole,
    client_key: &RedactedSigningKey,
    expected_server_pubkey: &[u8; 32],
) -> std::io::Result<UnixStream> {
    let mut stream = UnixStream::connect(path).await?;
    client_handshake(
        &mut stream,
        receiver_role,
        client_key,
        expected_server_pubkey,
    )
    .await?;
    Ok(stream)
}

/// Helper for converting [`IpcFrameError`] to `std::io::Error`.
#[must_use]
pub fn frame_error_to_io(err: IpcFrameError) -> std::io::Error {
    std::io::Error::new(std::io::ErrorKind::InvalidData, err.to_string())
}
