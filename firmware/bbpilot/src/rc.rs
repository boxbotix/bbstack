// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Non-blocking shared RC receiver IPC bridge (`RcPendingBridge` + `embassy-sync` `Watch`/`Signal`)
//! between `ARK FPV` `USART6` (`420,000`-baud 1-wire half-duplex `GHST` / 2-wire `CRSF`) DMA RX
//! task and the `1 kHz` `CommandMux` reflex loop.
//!
//! Guarantees:
//! - [`RcSharedState`] pairs [`McuRcEndpoint`] with [`RcPendingBridge`] inside a critical-section
//!   mutex held only for zero-allocation byte ingest and atomic drain (never across `.await` points),
//!   preserving any `link_quality == 0` disconnect (or `Auto` bus reset) ahead of a subsequent
//!   healthy recovery across both single DMA reads and multiple publications between `CommandMux`
//!   ticks.
//! - [`RC_MUX_WAKE`] wakes `main` immediately when an RC update arrives so `CommandMux` arbitrates
//!   within `< 2 ms` even if the `SPI1` IMU stops generating `PF2` `DRDY` edges.
//! - [`RC_SNAPSHOT_WATCH`] continues broadcasting the latest [`RcMuxSnapshot`] for auxiliary
//!   subscribers / diagnostics.

use core::cell::RefCell;

use bbcore::{CommandMux, CrsfInput, RcReceiverMode};
use bbcrsf::{
    McuRcEndpoint, RcMuxSnapshot, RcPendingBridge, RcPendingDrain, RcPhysicalBus, RcRxStep,
};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::{Receiver, Watch};

/// Maximum concurrent [`RC_SNAPSHOT_WATCH`] subscribers.
pub const RC_WATCH_RECEIVERS: usize = 2;

/// Watch channel broadcasting fresh [`RcMuxSnapshot`] updates from `USART6` for diagnostics.
pub static RC_SNAPSHOT_WATCH: Watch<CriticalSectionRawMutex, RcMuxSnapshot, RC_WATCH_RECEIVERS> =
    Watch::new();

/// Wakes the `1 kHz` reflex loop immediately whenever new RC continuity/channel state is ready,
/// bounding `DirectCrsfOverride` preemption independently of `PF2` `DRDY` completion.
pub static RC_MUX_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

struct RcSharedState {
    endpoint: McuRcEndpoint,
    bridge: RcPendingBridge,
    ever_published_healthy: bool,
}

impl RcSharedState {
    const fn new() -> Self {
        Self {
            endpoint: McuRcEndpoint::new_auto(),
            bridge: RcPendingBridge::new(),
            ever_published_healthy: false,
        }
    }
}

static RC_STATE: Mutex<CriticalSectionRawMutex, RefCell<RcSharedState>> =
    Mutex::new(RefCell::new(RcSharedState::new()));

/// Maps [`RcMuxSnapshot`] onto [`bbcore::CrsfInput`] for `CommandMux::update_crsf`.
#[inline]
#[must_use]
pub const fn snapshot_to_crsf_input(snap: &RcMuxSnapshot) -> CrsfInput {
    CrsfInput {
        last_frame_us: snap.last_frame_us,
        link_quality: snap.link_quality,
        arm_switch_active: snap.arm_switch_active,
        override_switch_active: snap.override_switch_active,
        roll_norm: snap.roll_norm,
        pitch_norm: snap.pitch_norm,
        yaw_norm: snap.yaw_norm,
        throttle_norm: snap.throttle_norm,
    }
}

/// Applies an [`RcPendingDrain`] to `mux` in strict causal order (disconnect reset first, then
/// recovered snapshot if any).
pub fn apply_drain_to_mux(mux: &mut CommandMux, drain: &RcPendingDrain) -> bool {
    let mut updated = false;
    if let Some(disc) = &drain.disconnect_snapshot {
        mux.update_crsf(snapshot_to_crsf_input(disc));
        updated = true;
    }
    if let Some(snap) = &drain.latest_snapshot {
        mux.update_crsf(snapshot_to_crsf_input(snap));
        updated = true;
    }
    updated
}

/// Atomically drains pending RC updates from [`RC_STATE`] and feeds them into `mux`.
pub fn drain_and_apply_rc_to_mux(mux: &mut CommandMux) -> bool {
    let drain = RC_STATE.lock(|cell| cell.borrow_mut().bridge.drain());
    apply_drain_to_mux(mux, &drain)
}

/// Configures [`RC_STATE`] from the persisted [`RcReceiverMode`] parameter at boot and returns
/// the initial [`RcPhysicalBus`] to bring up on `USART6`.
pub fn configure_rc_endpoint(mode: RcReceiverMode) -> RcPhysicalBus {
    let endpoint = match mode {
        RcReceiverMode::Auto => McuRcEndpoint::new_auto(),
        RcReceiverMode::GhstHalfDuplexPc6 => {
            McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplexPc6)
        }
        RcReceiverMode::CrsfFullDuplexPc6Pc7 => {
            McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplexPc6Pc7)
        }
        RcReceiverMode::GhstHalfDuplexPc7 => {
            McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplexPc7)
        }
    };
    let initial_bus = endpoint.active_bus();
    RC_STATE.lock(|cell| {
        *cell.borrow_mut() = RcSharedState {
            endpoint,
            bridge: RcPendingBridge::new(),
            ever_published_healthy: false,
        };
    });
    initial_bus
}

/// Obtains a [`Receiver`] subscribed to [`RC_SNAPSHOT_WATCH`].
#[must_use]
pub fn subscribe_rc_snapshots()
-> Option<Receiver<'static, CriticalSectionRawMutex, RcMuxSnapshot, RC_WATCH_RECEIVERS>> {
    RC_SNAPSHOT_WATCH.receiver()
}

/// Returns cumulative framing, CRC-8, payload, and hardware UART RX errors observed on `USART6`.
#[must_use]
pub fn rc_rx_error_count() -> u32 {
    RC_STATE.lock(|cell| cell.borrow().endpoint.rx_error_count())
}

/// Returns cumulative valid CRC-8 RC uplink frames (`GHST` or `CRSF`) decoded on `USART6`.
#[must_use]
pub fn rc_uplink_frames_ok() -> u32 {
    RC_STATE.lock(|cell| cell.borrow().endpoint.rx_uplink_frames_ok())
}

/// Returns `(active_bus, is_locked)` for `defmt` diagnostics.
#[must_use]
pub fn rc_bus_status() -> (RcPhysicalBus, bool) {
    RC_STATE.lock(|cell| {
        let guard = cell.borrow();
        (guard.endpoint.active_bus(), guard.endpoint.is_locked())
    })
}

/// Records a hardware `USART6` RX error (`Overrun`, `Framing`, `Noise`, `Parity`) in [`RC_STATE`].
pub fn record_rc_uart_error() {
    RC_STATE.lock(|cell| cell.borrow_mut().endpoint.note_hardware_rx_error());
}

/// Evaluates `Auto` bus scan dwell (`250 ms`) and lock-loss silence (`> 1_000 ms`) timers.
#[must_use]
pub fn poll_rc_bus_switch(now_mcu_us: u64) -> Option<RcPhysicalBus> {
    let (switched, wake_mux) = RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        let prev_proto = guard.endpoint.active_bus().protocol();
        let switched = guard.endpoint.poll_bus_switch(now_mcu_us);
        let mut wake = false;
        if switched.is_some() && guard.ever_published_healthy {
            guard.bridge.record_bus_reset(prev_proto, now_mcu_us);
            guard.ever_published_healthy = false;
            wake = true;
        }
        (switched, wake)
    });
    if wake_mux {
        RC_MUX_WAKE.signal(());
    }
    switched
}

/// Ingests received `420,000`-baud `USART6` bytes stamped at `rx_mcu_us`, preserving any
/// intermediate disconnect in [`RcPendingBridge`] and signalling [`RC_MUX_WAKE`].
pub fn ingest_rc_rx_chunk(rx_mcu_us: u64, bytes: &[u8]) -> RcRxStep {
    let (step, wake_mux, watch_snap) = RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        let proto = guard.endpoint.active_bus().protocol();
        let step = guard.endpoint.ingest_rx_bytes(rx_mcu_us, bytes);
        if step.latest_snapshot.is_some() {
            guard.ever_published_healthy = true;
        } else if step.saw_disconnect {
            guard.ever_published_healthy = false;
        }
        let changed = guard.bridge.record_step(proto, &step);
        let watch_snap = step.latest_snapshot.or({
            step.saw_disconnect.then_some(RcMuxSnapshot {
                protocol: proto,
                last_frame_us: step.disconnect_us,
                link_quality: 0,
                arm_switch_active: false,
                override_switch_active: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
                channels: [bbcrsf::CRSF_TICKS_MID; bbcrsf::CRSF_NUM_CHANNELS],
            })
        });
        (step, changed, watch_snap)
    });
    if let Some(snapshot) = watch_snap {
        RC_SNAPSHOT_WATCH.sender().send(snapshot);
    }
    if wake_mux {
        RC_MUX_WAKE.signal(());
    }
    step
}
