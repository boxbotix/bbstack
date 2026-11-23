// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Non-blocking shared RC receiver IPC channels (`embassy-sync` `Watch`) between `ARK FPV`
//! `USART6` (`420,000`-baud 1-wire half-duplex `GHST` / 2-wire `CRSF`) DMA RX task and the
//! `1 kHz` `CommandMux` reflex loop.
//!
//! Guarantees:
//! - [`RC_SNAPSHOT_WATCH`] publishes the freshest pre-arm-safe [`RcMuxSnapshot`] (`< 2 ms`
//!   hardware-isolated `DirectCrsfOverride` preemption) to up to [`RC_WATCH_RECEIVERS`] subscribers
//!   without ever blocking the `1 kHz` IMU/PWM loop on serial I/O.
//! - [`RC_ENDPOINT`] wraps [`McuRcEndpoint`] inside a critical-section mutex held only for
//!   zero-allocation byte ingest and `Auto` scan timer checks (never across `.await` points).

use core::cell::RefCell;

use bbcore::{CrsfInput, RcReceiverMode};
use bbcrsf::{McuRcEndpoint, RcMuxSnapshot, RcPhysicalBus, RcRxStep};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::{Receiver, Watch};

/// Maximum concurrent [`RC_SNAPSHOT_WATCH`] subscribers.
pub const RC_WATCH_RECEIVERS: usize = 2;

/// Watch channel broadcasting fresh [`RcMuxSnapshot`] updates from `USART6` to the `1 kHz` reflex loop.
pub static RC_SNAPSHOT_WATCH: Watch<CriticalSectionRawMutex, RcMuxSnapshot, RC_WATCH_RECEIVERS> =
    Watch::new();

static RC_ENDPOINT: Mutex<CriticalSectionRawMutex, RefCell<McuRcEndpoint>> =
    Mutex::new(RefCell::new(McuRcEndpoint::new_auto()));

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

/// Configures [`RC_ENDPOINT`] from the persisted [`RcReceiverMode`] parameter at boot and returns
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
    RC_ENDPOINT.lock(|cell| {
        *cell.borrow_mut() = endpoint;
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
    RC_ENDPOINT.lock(|cell| cell.borrow().rx_error_count())
}

/// Returns cumulative valid CRC-8 RC uplink frames (`GHST` or `CRSF`) decoded on `USART6`.
#[must_use]
pub fn rc_uplink_frames_ok() -> u32 {
    RC_ENDPOINT.lock(|cell| cell.borrow().rx_uplink_frames_ok())
}

/// Returns `(active_bus, is_locked)` for `defmt` diagnostics.
#[must_use]
pub fn rc_bus_status() -> (RcPhysicalBus, bool) {
    RC_ENDPOINT.lock(|cell| {
        let guard = cell.borrow();
        (guard.active_bus(), guard.is_locked())
    })
}

/// Records a hardware `USART6` RX error (`Overrun`, `Framing`, `Noise`, `Parity`) in [`RC_ENDPOINT`].
pub fn record_rc_uart_error() {
    RC_ENDPOINT.lock(|cell| cell.borrow_mut().note_hardware_rx_error());
}

/// Evaluates `Auto` bus scan dwell (`250 ms`) and lock-loss silence (`> 1_000 ms`) timers.
#[must_use]
pub fn poll_rc_bus_switch(now_mcu_us: u64) -> Option<RcPhysicalBus> {
    RC_ENDPOINT.lock(|cell| cell.borrow_mut().poll_bus_switch(now_mcu_us))
}

/// Ingests received `420,000`-baud `USART6` bytes stamped at `rx_mcu_us`, broadcasting any
/// pre-arm-safe [`RcMuxSnapshot`] to [`RC_SNAPSHOT_WATCH`].
pub fn ingest_rc_rx_chunk(rx_mcu_us: u64, bytes: &[u8]) -> RcRxStep {
    let step = RC_ENDPOINT.lock(|cell| cell.borrow_mut().ingest_rx_bytes(rx_mcu_us, bytes));
    if let Some(snapshot) = step.latest_snapshot {
        RC_SNAPSHOT_WATCH.sender().send(snapshot);
    }
    step
}
