// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Non-blocking shared companion-trunk IPC channels (`embassy-sync` `Watch` + `Signal`) between
//! `ARK FPV` `UART7` DMA RX/TX tasks and the `1 kHz` reflex loop.
//!
//! Guarantees:
//! - [`COMPANION_CMD_WATCH`] publishes the freshest `(rx_mcu_us, CompanionCommand)` to up to
//!   [`CMD_WATCH_RECEIVERS`] subscribers (`1 kHz` `CommandMux` + diagnostics).
//! - [`TELEMETRY_WATCH`] overwrites stale `250 Hz` [`McuTelemetry`] snapshots in place so the
//!   `1 kHz` loop never blocks on `PE10` (`CTS`) backpressure or unplugged companion cables.
//! - [`TRUNK_ENDPOINT`] wraps [`McuTrunkEndpoint`] inside a critical-section mutex held only for
//!   zero-allocation byte decode / frame encode (never across `.await` points), waking the TX task
//!   immediately via [`TRUNK_TX_WAKE`] whenever a priority `Ping -> Pong` arrives.

use core::cell::RefCell;

use bbwire::{
    ArmRequestFrame, CompanionCommand, DEFAULT_PENDING_PONGS, EncodeError, McuTelemetry,
    McuTrunkEndpoint, ParamSnapshot, TrunkRxStep,
};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::{Receiver, Watch};

/// Maximum concurrent [`COMPANION_CMD_WATCH`] subscribers.
pub const CMD_WATCH_RECEIVERS: usize = 2;

/// Maximum concurrent [`TELEMETRY_WATCH`] subscribers.
pub const TELEMETRY_WATCH_RECEIVERS: usize = 2;

/// Latest valid `(rx_mcu_us, CompanionCommand)` published by the `UART7` RX task.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StampedCompanionCommand {
    pub rx_mcu_us: u64,
    pub command: CompanionCommand,
}

/// Pending one-shot `(rx_mcu_us, ArmRequestFrame)` published by the `UART7` RX task and consumed
/// once by the `1 kHz` reflex loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StampedArmRequest {
    pub rx_mcu_us: u64,
    pub request: ArmRequestFrame,
}

struct TrunkSharedState {
    endpoint: McuTrunkEndpoint<DEFAULT_PENDING_PONGS>,
}

impl TrunkSharedState {
    const fn new() -> Self {
        Self {
            endpoint: McuTrunkEndpoint::new(),
        }
    }
}

/// Watch channel broadcasting fresh [`StampedCompanionCommand`] frames from the `UART7` RX task.
pub static COMPANION_CMD_WATCH: Watch<
    CriticalSectionRawMutex,
    StampedCompanionCommand,
    CMD_WATCH_RECEIVERS,
> = Watch::new();

/// Watch channel publishing `250 Hz` [`McuTelemetry`] frames from the `1 kHz` reflex loop to the
/// `UART7` TX task (overwriting stale telemetry if `CTS` holds transmission).
pub static TELEMETRY_WATCH: Watch<
    CriticalSectionRawMutex,
    McuTelemetry,
    TELEMETRY_WATCH_RECEIVERS,
> = Watch::new();

/// Wakes the `UART7` TX task immediately when a `Ping` queues a priority `Pong` or new telemetry
/// is published.
pub static TRUNK_TX_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Consume-once slot carrying at most one pending session-validated one-shot [`ArmRequestFrame`]
/// from the `UART7` RX task into the `1 kHz` reflex loop.
static ARM_REQUEST_SIGNAL: Signal<CriticalSectionRawMutex, StampedArmRequest> = Signal::new();

static TRUNK_ENDPOINT: Mutex<CriticalSectionRawMutex, RefCell<TrunkSharedState>> =
    Mutex::new(RefCell::new(TrunkSharedState::new()));

/// Seeds [`TRUNK_ENDPOINT`]'s boot `session_nonce` from per-boot hardware entropy before spawning
/// the `UART7` TX/RX tasks so every cold or warm MCU reset advertises a fresh non-zero
/// [`bbwire::HelloFrame::session_nonce`].
pub fn init_trunk_session_nonce(entropy_words: &[u32]) -> u32 {
    let nonce = bbwire::derive_boot_session_nonce(entropy_words);
    TRUNK_ENDPOINT.lock(|cell| {
        cell.borrow_mut().endpoint.reseed_session_nonce(nonce);
    });
    nonce
}

/// Obtains a [`Receiver`] subscribed to [`COMPANION_CMD_WATCH`].
#[must_use]
pub fn subscribe_companion_commands()
-> Option<Receiver<'static, CriticalSectionRawMutex, StampedCompanionCommand, CMD_WATCH_RECEIVERS>>
{
    COMPANION_CMD_WATCH.receiver()
}

/// Obtains a [`Receiver`] subscribed to [`TELEMETRY_WATCH`].
#[must_use]
pub fn subscribe_telemetry_frames()
-> Option<Receiver<'static, CriticalSectionRawMutex, McuTelemetry, TELEMETRY_WATCH_RECEIVERS>> {
    TELEMETRY_WATCH.receiver()
}

/// Publishes a `250 Hz` [`McuTelemetry`] snapshot without blocking and wakes the `UART7` TX task.
pub fn publish_mcu_telemetry(mut telemetry: McuTelemetry) {
    let (wire_crc_errors, wire_schema_mismatches) = TRUNK_ENDPOINT.lock(|cell| {
        let guard = cell.borrow();
        (
            guard.endpoint.crc_error_count(),
            guard.endpoint.schema_mismatch_count(),
        )
    });
    telemetry.crc_error_count = telemetry.crc_error_count.max(wire_crc_errors);
    telemetry.schema_mismatch_count = telemetry.schema_mismatch_count.max(wire_schema_mismatches);
    TELEMETRY_WATCH.sender().send(telemetry);
    TRUNK_TX_WAKE.signal(());
}

/// Returns cumulative wire/UART RX CRC/framing errors observed by [`McuTrunkEndpoint`].
#[must_use]
pub fn trunk_crc_error_count() -> u32 {
    TRUNK_ENDPOINT.lock(|cell| cell.borrow().endpoint.crc_error_count())
}

/// Returns cumulative pre-deserialize version/schema/direction mismatches observed by [`McuTrunkEndpoint`].
#[must_use]
pub fn trunk_schema_mismatch_count() -> u32 {
    TRUNK_ENDPOINT.lock(|cell| cell.borrow().endpoint.schema_mismatch_count())
}

/// Returns `true` when at least one `Ping` observation awaits priority `Pong` serialization.
#[must_use]
pub fn has_pending_pong() -> bool {
    TRUNK_ENDPOINT.lock(|cell| cell.borrow().endpoint.has_pending_pong())
}

/// Installs or updates the read-only [`ParamSnapshot`] queued after `Hello` in [`TRUNK_ENDPOINT`]
/// and wakes the `UART7` TX task immediately.
pub fn set_param_snapshot(snapshot: ParamSnapshot) {
    TRUNK_ENDPOINT.lock(|cell| {
        cell.borrow_mut().endpoint.set_param_snapshot(snapshot);
    });
    TRUNK_TX_WAKE.signal(());
}

/// Returns `true` when a priority `Pong`, immediate `Hello`, or pending `ParamSnapshot` control
/// frame awaits TX serialization.
#[must_use]
pub fn has_pending_control_frame() -> bool {
    TRUNK_ENDPOINT.lock(|cell| {
        let ep = &cell.borrow().endpoint;
        ep.has_pending_pong() || ep.has_pending_hello() || ep.has_pending_param_snapshot()
    })
}

/// Records a hardware UART RX error (`Overrun`, `Framing`, `Noise`, `Parity`) in [`TRUNK_ENDPOINT`].
pub fn record_uart_rx_error() {
    TRUNK_ENDPOINT.lock(|cell| cell.borrow_mut().endpoint.note_hardware_rx_error());
}

/// Atomically consumes any pending one-shot [`StampedArmRequest`] queued since the last tick.
#[must_use]
pub fn take_pending_arm_request() -> Option<StampedArmRequest> {
    ARM_REQUEST_SIGNAL.try_take()
}

/// Checks whether `(sync_ping_seq, sync_t3_mcu_us)` matches a current-session sent `Pong` within
/// `DEFAULT_MAX_SYNC_AGE_US` at `now_mcu_us` in [`TRUNK_ENDPOINT`].
#[must_use]
pub fn matches_recent_sent_pong(now_mcu_us: u64, sync_ping_seq: u32, sync_t3_mcu_us: u64) -> bool {
    TRUNK_ENDPOINT.lock(|cell| {
        cell.borrow()
            .endpoint
            .matches_recent_sent_pong(now_mcu_us, sync_ping_seq, sync_t3_mcu_us)
    })
}

/// Ingests received UART bytes stamped at `rx_mcu_us`, publishing any decoded [`CompanionCommand`]
/// to [`COMPANION_CMD_WATCH`], signalling any accepted [`ArmRequestFrame`] into
/// [`ARM_REQUEST_SIGNAL`], and waking [`TRUNK_TX_WAKE`] immediately if a `Ping` or new `Hello` arrived.
pub fn ingest_uart_rx_chunk(rx_mcu_us: u64, bytes: &[u8]) -> TrunkRxStep {
    let (step, wake_tx) = TRUNK_ENDPOINT.lock(|cell| {
        let mut guard = cell.borrow_mut();
        let step = guard.endpoint.ingest_rx_bytes(rx_mcu_us, bytes);
        let wake_tx = step.pongs_queued > 0 || guard.endpoint.has_pending_hello();
        (step, wake_tx)
    });

    if let Some((cmd_rx_us, command)) = step.latest_command {
        COMPANION_CMD_WATCH.sender().send(StampedCompanionCommand {
            rx_mcu_us: cmd_rx_us,
            command,
        });
    }
    if let Some((arm_rx_us, request)) = step.latest_arm_request {
        ARM_REQUEST_SIGNAL.signal(StampedArmRequest {
            rx_mcu_us: arm_rx_us,
            request,
        });
    }
    if wake_tx {
        TRUNK_TX_WAKE.signal(());
    }
    step
}

/// Encodes the next highest-priority outbound wire frame (`Pong` strictly ahead of `pending_telemetry`)
/// into `out`, returning `(encoded_len, consumed_telemetry)`.
pub fn encode_next_trunk_frame(
    tx_mcu_us: u64,
    pending_telemetry: Option<McuTelemetry>,
    out: &mut [u8],
) -> Result<(Option<usize>, bool), EncodeError> {
    TRUNK_ENDPOINT.lock(|cell| {
        let mut guard = cell.borrow_mut();
        let (slice_opt, used_telem) =
            guard
                .endpoint
                .encode_next_outbound(tx_mcu_us, pending_telemetry, out)?;
        Ok((slice_opt.map(<[u8]>::len), used_telem))
    })
}
