// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Async `0600` Unix stream IPC servers (`--ground-ipc`, `--vehicle-ipc`, off by default) and
//! authenticated plain IP/UDP C2+telemetry ground/vehicle daemons (`#168`, amended by
//! `comms-pivot-ip-mesh`).

use std::collections::HashMap;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use ed25519_dalek::VerifyingKey;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{UdpSocket, UnixListener, UnixStream};
use tokio::sync::{Mutex, watch};
use tokio::task::JoinHandle;

use crate::ipc::{
    IPC_HANDSHAKE_TIMEOUT_MS, IPC_HEADER_LEN, IpcFrame, IpcFrameError, IpcLinkTier, IpcPhase,
    IpcRole, RedactedSigningKey, ZERO_DEST_HASH, decode_header, decode_ipc_payload,
    encode_ipc_frame, random_nonce32, sign_client_auth, sign_server_challenge,
    validate_header_for_role_phase, validate_uxs_mavlink_v2, verify_client_auth,
    verify_server_challenge,
};
use crate::rf::{
    RF_MAX_DATAGRAM_LEN, RfPeerSession, TrafficClass, UxsRfMsg, decode_rf_envelope,
    encode_rf_envelope,
};
use crate::scheduler::{GroundScheduler, RouteTable, ScheduledRfTx, VehicleRoute};

/// Minimum interval between `SessionHello` retries so in-flight `SessionAck` replies across
/// high-latency (`>= 40 ms` RTT) RF links are not invalidated before arrival.
pub const RF_HANDSHAKE_RETRY_US: u64 = 500_000;
/// `LinkPing` cadence while locking `ClockSync` after a session commits (`50 ms`).
pub const RF_PING_INTERVAL_UNLOCKED_US: u64 = 50_000;
/// Steady-state `LinkPing` cadence once `ClockSync` is locked (`200 ms`).
pub const RF_PING_INTERVAL_LOCKED_US: u64 = 200_000;
/// Timeout before an unconfirmed/silent post-commit session (e.g., lost `SessionConfirm`) resets
/// and negotiates a fresh 3-way handshake (`600 ms`).
pub const RF_CONFIRM_LIVENESS_TIMEOUT_US: u64 = 600_000;
/// Peer liveness timeout before degrading a vehicle route to `Unavailable` (`1_000 ms`).
pub const RF_LINK_LIVENESS_TIMEOUT_US: u64 = 1_000_000;

/// Returns the shared host `CLOCK_MONOTONIC` timestamp in microseconds without `unsafe`.
/// All local IPC processes on the same host (`bbops`, `bblink`, `bbnav`) share this exact epoch.
#[must_use]
pub fn host_monotonic_us() -> u64 {
    #[cfg(unix)]
    {
        let ts = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
        let secs = u64::try_from(ts.tv_sec).unwrap_or(0);
        let nanos = u64::try_from(ts.tv_nsec).unwrap_or(0);
        secs.saturating_mul(1_000_000).saturating_add(nanos / 1_000)
    }
    #[cfg(not(unix))]
    {
        static FALLBACK_ORIGIN: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
        let origin = FALLBACK_ORIGIN.get_or_init(Instant::now);
        u64::try_from(origin.elapsed().as_micros()).unwrap_or(u64::MAX)
    }
}

#[derive(Debug, Clone, Copy)]
enum ClockSource {
    /// Shared host `CLOCK_MONOTONIC` plus an optional constant offset (0 in production).
    HostMonotonic { offset_us: u64 },
    /// Deterministic caller-chosen `Instant` origin (for host tests).
    Relative { origin: Instant, offset_us: u64 },
}

/// Monotonic clock helper returning microseconds from the shared host `CLOCK_MONOTONIC` epoch by
/// default, with optional constant offset or synthetic origin for cross-node tests.
#[derive(Debug, Clone, Copy)]
pub struct MonotonicClock {
    source: ClockSource,
}

impl MonotonicClock {
    /// Production clock reading the shared host `CLOCK_MONOTONIC` epoch directly.
    #[must_use]
    pub const fn host_monotonic() -> Self {
        Self {
            source: ClockSource::HostMonotonic { offset_us: 0 },
        }
    }

    /// Alias for [`Self::host_monotonic`] so callers default to the shared host epoch.
    #[must_use]
    pub const fn now_origin() -> Self {
        Self::host_monotonic()
    }

    /// Shared host `CLOCK_MONOTONIC` shifted by a constant `offset_us` (useful for simulating
    /// independent ground vs vehicle host clock origins in tests).
    #[must_use]
    pub const fn with_offset_us(offset_us: u64) -> Self {
        Self {
            source: ClockSource::HostMonotonic { offset_us },
        }
    }

    /// Relative clock anchored at a caller-chosen `Instant` plus `offset_us`.
    #[must_use]
    pub const fn with_origin_and_offset_us(origin: Instant, offset_us: u64) -> Self {
        Self {
            source: ClockSource::Relative { origin, offset_us },
        }
    }

    #[must_use]
    pub fn now_us(&self) -> u64 {
        match self.source {
            ClockSource::HostMonotonic { offset_us } => {
                host_monotonic_us().saturating_add(offset_us)
            }
            ClockSource::Relative { origin, offset_us } => {
                let elapsed = u64::try_from(origin.elapsed().as_micros()).unwrap_or(u64::MAX);
                offset_us.saturating_add(elapsed)
            }
        }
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

/// Reads and structurally validates one IPC frame for `receiver_role` and `phase`, validating
/// `(version, flags, channel, msg_type, payload_len)` BEFORE awaiting any payload bytes.
pub async fn read_ipc_frame_for_phase<R>(
    stream: &mut R,
    receiver_role: IpcRole,
    phase: IpcPhase,
) -> Result<IpcFrame, std::io::Error>
where
    R: AsyncReadExt + Unpin,
{
    let mut hdr_buf = [0u8; IPC_HEADER_LEN];
    stream.read_exact(&mut hdr_buf).await?;
    let hdr = decode_header(&hdr_buf)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))?;
    validate_header_for_role_phase(receiver_role, phase, hdr)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))?;
    let mut payload = vec![0u8; usize::from(hdr.payload_len)];
    if !payload.is_empty() {
        stream.read_exact(&mut payload).await?;
    }
    decode_ipc_payload(receiver_role, hdr, &payload)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e.to_string()))
}

/// Reads and structurally validates one post-handshake (`Established`) IPC frame for `receiver_role`.
pub async fn read_ipc_frame<R>(
    stream: &mut R,
    receiver_role: IpcRole,
) -> Result<IpcFrame, std::io::Error>
where
    R: AsyncReadExt + Unpin,
{
    read_ipc_frame_for_phase(stream, receiver_role, IpcPhase::Established).await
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
        let frame = read_ipc_frame_for_phase(stream, receiver_role, IpcPhase::AwaitHello).await?;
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

        let auth = read_ipc_frame_for_phase(stream, receiver_role, IpcPhase::AwaitAuth).await?;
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

        let frame =
            read_ipc_frame_for_phase(stream, receiver_role, IpcPhase::AwaitChallenge).await?;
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

        let ready = read_ipc_frame_for_phase(stream, receiver_role, IpcPhase::AwaitReady).await?;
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

/// Tracks the exact Unix socket inode owned by this listener so shutdown removes ONLY the socket
/// created by this instance and never unlinks unrelated files or replacement listeners.
#[derive(Debug)]
pub struct OwnedSocketPath {
    path: PathBuf,
    #[cfg(unix)]
    dev: u64,
    #[cfg(unix)]
    ino: u64,
    cleaned: bool,
}

impl OwnedSocketPath {
    /// Removes the socket file iff the path still points to this listener's exact socket inode.
    pub fn cleanup(&mut self) {
        if self.cleaned {
            return;
        }
        self.cleaned = true;
        let Ok(meta) = std::fs::symlink_metadata(&self.path) else {
            return;
        };
        #[cfg(unix)]
        {
            use std::os::unix::fs::{FileTypeExt, MetadataExt};
            if meta.file_type().is_socket() && meta.dev() == self.dev && meta.ino() == self.ino {
                let _ = std::fs::remove_file(&self.path);
            }
        }
        #[cfg(not(unix))]
        {
            let _ = meta;
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

impl Drop for OwnedSocketPath {
    fn drop(&mut self) {
        self.cleanup();
    }
}

/// Binds a Unix domain stream listener with strict `0600` file permissions, failing closed if ANY
/// file, symlink, directory, or existing socket already occupies `path`.
pub fn bind_unix_0600(path: &Path) -> std::io::Result<(UnixListener, OwnedSocketPath)> {
    match std::fs::symlink_metadata(path) {
        Ok(_) => {
            return Err(std::io::Error::new(
                std::io::ErrorKind::AlreadyExists,
                format!(
                    "refusing to overwrite occupied IPC path '{}'",
                    path.display()
                ),
            ));
        }
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {}
        Err(err) => return Err(err),
    }
    let listener = UnixListener::bind(path)?;
    #[cfg(unix)]
    let (dev, ino) = {
        use std::os::unix::fs::{MetadataExt, PermissionsExt};
        if let Err(err) = std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600)) {
            let _ = std::fs::remove_file(path);
            return Err(err);
        }
        let meta = std::fs::symlink_metadata(path)?;
        (meta.dev(), meta.ino())
    };
    let owned = OwnedSocketPath {
        path: path.to_path_buf(),
        #[cfg(unix)]
        dev,
        #[cfg(unix)]
        ino,
        cleaned: false,
    };
    Ok((listener, owned))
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
    pub rf_peers: Vec<RfPeerConfig>,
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
    owned_ipc: Option<OwnedSocketPath>,
    scheduler: Arc<Mutex<GroundScheduler>>,
    ground_tiers_tx: watch::Sender<Vec<([u8; 16], IpcLinkTier)>>,
    clock: MonotonicClock,
}

impl GroundDaemonHandle {
    #[must_use]
    pub const fn udp_addr(&self) -> SocketAddr {
        self.udp_addr
    }

    /// Updates a vehicle's link tier under the scheduler lock and publishes the new
    /// coalesced `LinkState` watch snapshot atomically.
    pub async fn set_vehicle_tier(&self, sysid: u8, tier: IpcLinkTier) -> bool {
        let mut sched = self.scheduler.lock().await;
        if sched
            .set_vehicle_tier(sysid, tier, self.clock.now_us())
            .is_some()
        {
            let _ = self.ground_tiers_tx.send_replace(snapshot_tiers(&sched));
            true
        } else {
            false
        }
    }

    pub async fn stop(mut self) {
        let _ = self.stop.send(true);
        let _ = self.task.await;
        if let Some(mut owned) = self.owned_ipc.take() {
            owned.cleanup();
        }
    }
}

fn snapshot_tiers(sched: &GroundScheduler) -> Vec<([u8; 16], IpcLinkTier)> {
    sched
        .initial_link_state_snapshot()
        .into_iter()
        .filter_map(|f| match f {
            IpcFrame::LinkState {
                dest_hash,
                link_tier,
            } => Some((dest_hash, link_tier)),
            _ => None,
        })
        .collect()
}

fn validate_ground_daemon_config(
    cfg: &GroundDaemonConfig,
) -> Result<(RouteTable, HashMap<[u8; 16], RfPeerConfig>), String> {
    if cfg.local_dest_hash == ZERO_DEST_HASH {
        return Err("ground local_dest_hash [0; 16] is forbidden".to_string());
    }
    if cfg.ground_ipc_path.is_some() != cfg.authorized_bbops_pubkey.is_some() {
        return Err("ground_ipc_path and authorized_bbops_pubkey must be paired".to_string());
    }
    if let Some(pk) = cfg.authorized_bbops_pubkey
        && VerifyingKey::from_bytes(&pk).is_err()
    {
        return Err("authorized_bbops_pubkey is not a valid Ed25519 key".to_string());
    }
    let routes = RouteTable::new(&cfg.vehicles)?;
    let mut peer_map = HashMap::with_capacity(cfg.rf_peers.len());
    for peer in &cfg.rf_peers {
        if peer.dest_hash == ZERO_DEST_HASH {
            return Err("RF peer dest_hash [0; 16] is forbidden".to_string());
        }
        if peer.dest_hash == cfg.local_dest_hash {
            return Err("RF peer dest_hash collides with ground local_dest_hash".to_string());
        }
        if VerifyingKey::from_bytes(&peer.pubkey).is_err() {
            return Err(format!(
                "RF peer {:02x?} has invalid Ed25519 pubkey",
                peer.dest_hash
            ));
        }
        if routes.sysid_for_dest(&peer.dest_hash).is_none() {
            return Err(format!(
                "RF peer {:02x?} has no matching vehicle route",
                peer.dest_hash
            ));
        }
        if peer_map.insert(peer.dest_hash, peer.clone()).is_some() {
            return Err(format!(
                "duplicate RF peer dest_hash {:02x?}",
                peer.dest_hash
            ));
        }
    }
    for route in routes.vehicles_ascending() {
        if route.dest_hash == cfg.local_dest_hash {
            return Err(format!(
                "vehicle sysid {} dest_hash collides with ground local_dest_hash",
                route.sysid
            ));
        }
        if !peer_map.contains_key(&route.dest_hash) {
            return Err(format!(
                "vehicle sysid {} ({:02x?}) is missing a matching RF peer",
                route.sysid, route.dest_hash
            ));
        }
    }
    Ok((routes, peer_map))
}

/// Starts a ground `bblink` node. When `ground_ipc_path` is `None`, opens ZERO Unix sockets.
/// Validates unique 1-to-1 vehicle/peer bindings and keys BEFORE binding UDP or UDS listeners.
pub async fn start_ground_daemon(cfg: GroundDaemonConfig) -> Result<GroundDaemonHandle, String> {
    let (routes, peer_map) = validate_ground_daemon_config(&cfg)?;
    let udp = Arc::new(
        UdpSocket::bind(cfg.udp_bind)
            .await
            .map_err(|e| format!("ground UDP bind {}: {e}", cfg.udp_bind))?,
    );
    let udp_addr = udp.local_addr().map_err(|e| e.to_string())?;
    let (ipc_listener, owned_ipc) = match &cfg.ground_ipc_path {
        Some(path) => {
            let (listener, owned) = bind_unix_0600(path)
                .map_err(|e| format!("ground IPC bind {}: {e}", path.display()))?;
            (Some(listener), Some(owned))
        }
        None => (None, None),
    };

    let now_us = cfg.clock.now_us();
    let initial_scheduler = GroundScheduler::new(routes, &cfg.initial_vehicle_tiers, now_us);
    let (ground_tiers_tx, _ground_tiers_rx) = watch::channel(snapshot_tiers(&initial_scheduler));
    let scheduler = Arc::new(Mutex::new(initial_scheduler));
    let mut sessions = HashMap::with_capacity(peer_map.len());
    let mut peer_last_liveness: HashMap<[u8; 16], Option<u64>> =
        HashMap::with_capacity(peer_map.len());
    for dest_hash in peer_map.keys() {
        sessions.insert(
            *dest_hash,
            RfPeerSession::new(cfg.local_dest_hash, *dest_hash),
        );
        let init_alive = {
            let sched = scheduler.lock().await;
            sched
                .routes()
                .sysid_for_dest(dest_hash)
                .and_then(|sid| sched.vehicle_tier(sid))
                == Some(IpcLinkTier::MeshHighRate)
        };
        peer_last_liveness.insert(*dest_hash, init_alive.then_some(now_us));
    }
    let peer_map = Arc::new(peer_map);
    let sessions = Arc::new(Mutex::new(sessions));
    let (ipc_tx, mut ipc_rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
    let (stop, mut stop_rx) = watch::channel(false);

    // Spawn optional UDS server task (single active authenticated client at a time).
    let active_client_tx = Arc::new(Mutex::new(None::<tokio::sync::mpsc::Sender<IpcFrame>>));
    let uds_task = if let (Some(listener), Some(client_pub)) =
        (ipc_listener, cfg.authorized_bbops_pubkey)
    {
        let server_key = cfg.local_key.clone();
        let sched = Arc::clone(&scheduler);
        let tiers_watch_tx = ground_tiers_tx.clone();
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
                        // Subscribe to coalesced LinkState watch BEFORE capturing the initial
                        // snapshot so any tier transition occurring during snapshot writes or
                        // under queue backpressure is guaranteed to deliver the latest tier.
                        let mut client_tiers_rx = tiers_watch_tx.subscribe();
                        let (tx, mut rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
                        *client_out_slot.lock().await = Some(tx.clone());
                        let (mut reader, mut writer) = stream.into_split();
                        let mut writer_task = tokio::spawn(async move {
                            let mut last_sent = client_tiers_rx.borrow_and_update().clone();
                            for &(dest_hash, link_tier) in &last_sent {
                                let frame = IpcFrame::LinkState {
                                    dest_hash,
                                    link_tier,
                                };
                                if write_ipc_frame(&mut writer, &frame).await.is_err() {
                                    return;
                                }
                            }
                            loop {
                                tokio::select! {
                                    biased;
                                    res = client_tiers_rx.changed() => {
                                        if res.is_err() {
                                            break;
                                        }
                                        let latest = client_tiers_rx.borrow_and_update().clone();
                                        for (idx, &(dest_hash, link_tier)) in latest.iter().enumerate() {
                                            if last_sent.get(idx).copied() != Some((dest_hash, link_tier)) {
                                                let frame = IpcFrame::LinkState {
                                                    dest_hash,
                                                    link_tier,
                                                };
                                                if write_ipc_frame(&mut writer, &frame).await.is_err() {
                                                    return;
                                                }
                                            }
                                        }
                                        last_sent = latest;
                                    }
                                    Some(f) = rx.recv() => {
                                        if write_ipc_frame(&mut writer, &f).await.is_err() {
                                            break;
                                        }
                                    }
                                    else => break,
                                }
                            }
                        });
                        loop {
                            tokio::select! {
                                _ = uds_stop.changed() => break,
                                _ = &mut writer_task => break,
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

    let task_scheduler = Arc::clone(&scheduler);
    let task_tiers_tx = ground_tiers_tx.clone();
    // Main ground RF UDP + scheduler + liveness pump task.
    let task = tokio::spawn(async move {
        let scheduler = task_scheduler;
        let ground_tiers_tx = task_tiers_tx;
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
                            let (outcome, active_liveness) = {
                                let mut map = sessions.lock().await;
                                if let Some(sess) = map.get_mut(&env.sender_dest_hash) {
                                    let prev_rx = sess.last_rx_seq();
                                    let res = sess.handle_link_ctrl(&env, rx_us, None).ok();
                                    let ping_accepted = sess.active_session_id().is_some()
                                        && sess.last_rx_seq() > prev_rx;
                                    let committed = res.as_ref().is_some_and(|o| o.session_committed);
                                    (res, committed || ping_accepted)
                                } else {
                                    (None, false)
                                }
                            };
                            if let Some(outcome) = outcome {
                                if active_liveness {
                                    peer_last_liveness.insert(env.sender_dest_hash, Some(rx_us));
                                    let mut sched = scheduler.lock().await;
                                    if let Some(sysid) =
                                        sched.routes().sysid_for_dest(&env.sender_dest_hash)
                                    {
                                        if outcome.session_committed {
                                            sched.fence_vehicle_reconnect(sysid, rx_us);
                                        }
                                        if sched
                                            .set_vehicle_tier(
                                                sysid,
                                                IpcLinkTier::MeshHighRate,
                                                rx_us,
                                            )
                                            .is_some()
                                        {
                                            let _ = ground_tiers_tx.send_replace(snapshot_tiers(&sched));
                                        }
                                    }
                                }
                                if let (Some(rep), Some(peer)) =
                                    (outcome.reply, peer_map.get(&env.sender_dest_hash))
                                    && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &rep)
                                {
                                    let _ = udp.send_to(&bytes, peer.udp_addr).await;
                                }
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
                            peer_last_liveness.insert(env.sender_dest_hash, Some(rx_us));
                            {
                                let mut sched = scheduler.lock().await;
                                if let Some(sysid) =
                                    sched.routes().sysid_for_dest(&env.sender_dest_hash)
                                    && sched
                                        .set_vehicle_tier(sysid, IpcLinkTier::MeshHighRate, rx_us)
                                        .is_some()
                                {
                                    let _ = ground_tiers_tx.send_replace(snapshot_tiers(&sched));
                                }
                            }
                            match UxsRfMsg::decode(&env.inner_payload) {
                                Ok(UxsRfMsg::UxsTelemetry { sysid, mavlink_frame }) => {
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
                                Ok(UxsRfMsg::CmdReject {
                                    sysid,
                                    rejected_type,
                                    rejected_cmd,
                                    reason,
                                }) => {
                                    let route_ok = scheduler
                                        .lock()
                                        .await
                                        .routes()
                                        .sysid_for_dest(&env.sender_dest_hash)
                                        == Some(sysid);
                                    if route_ok {
                                        let _ = ipc_tx.try_send(IpcFrame::CmdReject {
                                            sysid,
                                            rejected_type,
                                            rejected_cmd,
                                            reason,
                                        });
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
                _ = pump.tick() => {
                    let tx_us = cfg.clock.now_us();
                    // Check per-route RF liveness timeouts and emit LinkState deltas on loss.
                    for (&dest_hash, last_seen) in &mut peer_last_liveness {
                        if let Some(seen_us) = *last_seen
                            && tx_us.saturating_sub(seen_us) > RF_LINK_LIVENESS_TIMEOUT_US
                        {
                            *last_seen = None;
                            let mut sched = scheduler.lock().await;
                            if let Some(sysid) = sched.routes().sysid_for_dest(&dest_hash)
                                && sched
                                    .set_vehicle_tier(sysid, IpcLinkTier::Unavailable, tx_us)
                                    .is_some()
                            {
                                let _ = ground_tiers_tx.send_replace(snapshot_tiers(&sched));
                            }
                        }
                    }

                    loop {
                        let next = scheduler.lock().await.pop_next_tx(tx_us);
                        let Some(item) = next else { break };
                        let (target, class, inner) = match item {
                            ScheduledRfTx::UxsVelocity { dest_hash, payload, .. } => {
                                (dest_hash, TrafficClass::UxsC2, payload.to_vec())
                            }
                            ScheduledRfTx::UxsSupervisory { dest_hash, payload, .. } => {
                                (dest_hash, TrafficClass::UxsC2, payload.to_vec())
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
        owned_ipc,
        scheduler,
        ground_tiers_tx,
        clock: cfg.clock,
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
    owned_ipc: Option<OwnedSocketPath>,
    tier_tx: watch::Sender<IpcLinkTier>,
    clock_locked_rx: watch::Receiver<bool>,
}

impl VehicleDaemonHandle {
    #[must_use]
    pub const fn udp_addr(&self) -> SocketAddr {
        self.udp_addr
    }

    pub fn set_link_tier(&self, tier: IpcLinkTier) {
        let _ = self.tier_tx.send_replace(tier);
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

    pub async fn stop(mut self) {
        let _ = self.stop.send(true);
        let _ = self.task.await;
        if let Some(mut owned) = self.owned_ipc.take() {
            owned.cleanup();
        }
    }
}

fn validate_vehicle_daemon_config(cfg: &VehicleDaemonConfig) -> Result<(), String> {
    if cfg.vehicle_route.sysid == 0 || cfg.vehicle_route.sysid == u8::MAX {
        return Err("vehicle sysid must be in 1..=254".to_string());
    }
    if cfg.vehicle_route.dest_hash == ZERO_DEST_HASH {
        return Err("vehicle dest_hash must be non-zero".to_string());
    }
    if cfg.ground_peer.dest_hash == ZERO_DEST_HASH {
        return Err("ground_peer dest_hash must be non-zero".to_string());
    }
    if cfg.ground_peer.dest_hash == cfg.vehicle_route.dest_hash {
        return Err("ground_peer dest_hash collides with vehicle dest_hash".to_string());
    }
    if VerifyingKey::from_bytes(&cfg.ground_peer.pubkey).is_err() {
        return Err("ground_peer pubkey is not a valid Ed25519 key".to_string());
    }
    if cfg.vehicle_ipc_path.is_some() != cfg.authorized_bbnav_pubkey.is_some() {
        return Err("vehicle_ipc_path and authorized_bbnav_pubkey must be paired".to_string());
    }
    if let Some(pk) = cfg.authorized_bbnav_pubkey
        && VerifyingKey::from_bytes(&pk).is_err()
    {
        return Err("authorized_bbnav_pubkey is not a valid Ed25519 key".to_string());
    }
    Ok(())
}

/// Starts a vehicle `bblink` node bridging authenticated UDP RF (`ground_peer`) and vehicle-local
/// `0600` UDS (`--vehicle-ipc` -> `bbnav`: `bblink` sends `LinkState` & bounded commands to `bbnav`,
/// `bbnav` returns `0xB1` `UxsTelemetry` & `CmdReject`).
pub async fn start_vehicle_daemon(cfg: VehicleDaemonConfig) -> Result<VehicleDaemonHandle, String> {
    validate_vehicle_daemon_config(&cfg)?;
    let udp = Arc::new(
        UdpSocket::bind(cfg.udp_bind)
            .await
            .map_err(|e| format!("vehicle UDP bind {}: {e}", cfg.udp_bind))?,
    );
    let udp_addr = udp.local_addr().map_err(|e| e.to_string())?;
    let (ipc_listener, owned_ipc) = match &cfg.vehicle_ipc_path {
        Some(path) => {
            let (listener, owned) = bind_unix_0600(path)
                .map_err(|e| format!("vehicle IPC bind {}: {e}", path.display()))?;
            (Some(listener), Some(owned))
        }
        None => (None, None),
    };

    let (tier_tx, _tier_rx) = watch::channel(cfg.initial_link_tier);
    let (clock_locked_tx, clock_locked_rx) = watch::channel(false);
    let (stop, mut stop_rx) = watch::channel(false);
    let (from_bbnav_tx, mut from_bbnav_rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
    let active_bbnav_tx = Arc::new(Mutex::new(None::<tokio::sync::mpsc::Sender<IpcFrame>>));

    let uds_task = if let (Some(listener), Some(bbnav_pub)) =
        (ipc_listener, cfg.authorized_bbnav_pubkey)
    {
        let server_key = cfg.local_key.clone();
        let route = cfg.vehicle_route;
        let out_slot = Arc::clone(&active_bbnav_tx);
        let tier_watch_tx = tier_tx.clone();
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
                        // Subscribe to coalesced LinkState watch BEFORE reading the initial
                        // snapshot so any tier transition during snapshot write or backpressure
                        // always delivers the latest tier delta cleanly.
                        let mut client_tier_rx = tier_watch_tx.subscribe();
                        let (tx, mut rx) = tokio::sync::mpsc::channel::<IpcFrame>(256);
                        *out_slot.lock().await = Some(tx);
                        let (mut reader, mut writer) = stream.into_split();
                        let mut writer_task = tokio::spawn(async move {
                            let mut last_tier = *client_tier_rx.borrow_and_update();
                            let initial_frame = IpcFrame::LinkState {
                                dest_hash: route.dest_hash,
                                link_tier: last_tier,
                            };
                            if write_ipc_frame(&mut writer, &initial_frame).await.is_err() {
                                return;
                            }
                            loop {
                                tokio::select! {
                                    biased;
                                    res = client_tier_rx.changed() => {
                                        if res.is_err() {
                                            break;
                                        }
                                        let tier = *client_tier_rx.borrow_and_update();
                                        if tier != last_tier {
                                            let frame = IpcFrame::LinkState {
                                                dest_hash: route.dest_hash,
                                                link_tier: tier,
                                            };
                                            if write_ipc_frame(&mut writer, &frame).await.is_err() {
                                                return;
                                            }
                                            last_tier = tier;
                                        }
                                    }
                                    Some(f) = rx.recv() => {
                                        if write_ipc_frame(&mut writer, &f).await.is_err() {
                                            break;
                                        }
                                    }
                                    else => break,
                                }
                            }
                        });
                        loop {
                            tokio::select! {
                                _ = uds_stop.changed() => break,
                                _ = &mut writer_task => break,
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

    let task_tier_tx = tier_tx.clone();
    let task = tokio::spawn(async move {
        let mut session =
            RfPeerSession::new(cfg.vehicle_route.dest_hash, cfg.ground_peer.dest_hash);
        let mut buf = [0u8; RF_MAX_DATAGRAM_LEN + 64];
        let mut ctrl_tick = tokio::time::interval(Duration::from_millis(25));
        ctrl_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

        let mut session_committed_us: Option<u64> = None;
        let mut last_pong_rx_us: Option<u64> = None;
        let mut last_ping_tx_us: Option<u64> = None;
        let mut was_liveness_up = false;

        // Kick off 3-way authenticated session handshake immediately.
        let init_us = cfg.clock.now_us();
        if let Ok(Some(hello)) = session.maybe_start_handshake(init_us, RF_HANDSHAKE_RETRY_US)
            && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &hello)
        {
            let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
        }

        loop {
            tokio::select! {
                _ = stop_rx.changed() => break,
                Some(ipc_in) = from_bbnav_rx.recv() => {
                    match ipc_in {
                        IpcFrame::UxsTelemetry { sysid, mavlink_frame } => {
                            if sysid == cfg.vehicle_route.sysid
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
                        IpcFrame::CmdReject {
                            sysid,
                            rejected_type,
                            rejected_cmd,
                            reason,
                        } => {
                            if sysid == cfg.vehicle_route.sysid
                                && let Ok(inner) = UxsRfMsg::encode_cmd_reject(
                                    sysid,
                                    rejected_type,
                                    rejected_cmd,
                                    reason,
                                )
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
                        _ => {}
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
                                    session_committed_us = Some(rx_v);
                                    last_pong_rx_us = None;
                                    last_ping_tx_us = None;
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
                                    last_ping_tx_us = Some(rx_v);
                                    let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                                }
                                if outcome.clock_updated {
                                    last_pong_rx_us = Some(rx_v);
                                    let locked = session.clock.is_locked_at(rx_v);
                                    if locked && !was_liveness_up {
                                        was_liveness_up = true;
                                        if *task_tier_tx.borrow() != IpcLinkTier::MeshHighRate {
                                            let _ = task_tier_tx.send_replace(IpcLinkTier::MeshHighRate);
                                        }
                                    }
                                    let _ = clock_locked_tx.send(locked);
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
                            let tier = *task_tier_tx.borrow();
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
                                UxsRfMsg::UxsTelemetry { .. } | UxsRfMsg::CmdReject { .. } => None,
                            };
                            if let (Some(frame), Some(tx)) =
                                (forward, active_bbnav_tx.lock().await.as_ref())
                            {
                                let _ = tx.try_send(frame);
                            }
                        }
                    }
                }
                _ = ctrl_tick.tick() => {
                    let now_v = cfg.clock.now_us();
                    // Detect lost Confirm (session committed, zero Pongs past confirm timeout) or
                    // dead/restarted ground (no Pong past liveness timeout): reset and re-handshake.
                    let session_dead = if session.active_session_id().is_some() {
                        match (last_pong_rx_us, session_committed_us) {
                            (Some(last_pong), _) => {
                                now_v.saturating_sub(last_pong) > RF_LINK_LIVENESS_TIMEOUT_US
                            }
                            (None, Some(committed)) => {
                                now_v.saturating_sub(committed) > RF_CONFIRM_LIVENESS_TIMEOUT_US
                            }
                            (None, None) => true,
                        }
                    } else {
                        false
                    };
                    if session_dead {
                        session.reset_for_rehandshake();
                        session_committed_us = None;
                        last_pong_rx_us = None;
                        last_ping_tx_us = None;
                    }

                    let locked = session.clock.is_locked_at(now_v);
                    let _ = clock_locked_tx.send(locked);
                    if !locked && was_liveness_up {
                        was_liveness_up = false;
                        if *task_tier_tx.borrow() != IpcLinkTier::Unavailable {
                            let _ = task_tier_tx.send_replace(IpcLinkTier::Unavailable);
                        }
                    }

                    if session.active_session_id().is_none() {
                        if let Ok(Some(hello)) =
                            session.maybe_start_handshake(now_v, RF_HANDSHAKE_RETRY_US)
                            && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &hello)
                        {
                            let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                        }
                    } else {
                        let ping_interval = if locked {
                            RF_PING_INTERVAL_LOCKED_US
                        } else {
                            RF_PING_INTERVAL_UNLOCKED_US
                        };
                        let due = last_ping_tx_us
                            .is_none_or(|t| now_v.saturating_sub(t) >= ping_interval);
                        if due
                            && let Some(ping) = session.build_link_ping(now_v)
                            && let Ok(bytes) = encode_rf_envelope(cfg.local_key.inner(), &ping)
                        {
                            last_ping_tx_us = Some(now_v);
                            let _ = udp.send_to(&bytes, cfg.ground_peer.udp_addr).await;
                        }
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
        owned_ipc,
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
