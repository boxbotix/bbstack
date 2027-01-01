// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Non-blocking shared RC receiver and `CommandMux` IPC module (`ThreadModeRawMutex` + `embassy-sync`
//! `Watch`/`Signal`) between `ARK FPV` `USART6` (`420,000`-baud 1-wire half-duplex `GHST` / 2-wire
//! `CRSF`) DMA RX task and the `1 kHz` `CommandMux` reflex loop.
//!
//! Guarantees:
//! - [`RcSharedState`] pairs [`McuRcEndpoint`] directly with [`CommandMux`] inside a
//!   [`ThreadModeRawMutex`] mutex (single-core cooperative `executor-thread`; never masks hardware
//!   interrupts and never held across `.await` points), applying every decoded [`RcMuxSnapshot`]
//!   directly to [`CommandMux::update_crsf`] in wire arrival order with zero intermediate queue or
//!   overflow ceiling.
//! - [`poll_rc_bus_switch`] checks `mux.is_armed() || board_arm_inhibit` directly under the same
//!   lock so `Auto` scan unlock/switching is unconditionally inhibited while armed.
//! - [`RC_MUX_WAKE`] wakes `main` immediately when an RC update arrives, targeting a modelled
//!   `< 2 ms` preemption budget even if the `SPI1` IMU stops generating `PF2` `DRDY` edges
//!   (physical end-to-end override latency remains unmeasured on hardware).
//! - [`RC_SNAPSHOT_WATCH`] continues broadcasting the latest [`RcMuxSnapshot`] for auxiliary
//!   subscribers / diagnostics.

use core::cell::RefCell;

use bbcore::{
    CommandMux, JointBusTelemetry, LeggedPostureSupervisor, LeggedSupervisorConfig,
    LeggedSupervisorOutput, MuxOutput, NetworkArmReject, NetworkArmRequest, RcReceiverMode,
};
use bbcrsf::{McuRcEndpoint, RcChannelMap, RcMuxSnapshot, RcPhysicalBus, RcRxStep};
use bbwire::{CompanionCommand, VehicleDomain};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, ThreadModeRawMutex};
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
    mux: CommandMux,
    legged_supervisor: Option<LeggedPostureSupervisor>,
    board_arm_inhibit: bool,
    ever_published_healthy: bool,
}

impl RcSharedState {
    const fn new() -> Self {
        Self {
            endpoint: McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex),
            mux: CommandMux::new(),
            legged_supervisor: None,
            board_arm_inhibit: false,
            ever_published_healthy: false,
        }
    }
}

static RC_STATE: Mutex<ThreadModeRawMutex, RefCell<RcSharedState>> =
    Mutex::new(RefCell::new(RcSharedState::new()));

/// Installs the boot-configured [`CommandMux`] (and, for `Biped` or `Quadruped`, its paired
/// [`LeggedPostureSupervisor`]) into [`RC_STATE`] before spawning the `USART6` receiver task so
/// every decoded RC snapshot and step applies directly to the provisioned domain/policy.
pub fn install_command_mux(mux: CommandMux) {
    let legged_supervisor = mux
        .domain()
        .and_then(LeggedSupervisorConfig::default_for_domain)
        .map(LeggedPostureSupervisor::new);
    RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        guard.mux = mux;
        guard.legged_supervisor = legged_supervisor;
    });
}

/// Publishes the board-level arm inhibit bit (`board.is_armed()`) into [`RC_STATE`] and updates
/// `Auto` bus-scan inhibit timing at `now_mcu_us`.
pub fn set_board_arm_inhibit(inhibited: bool, now_mcu_us: u64) {
    RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        guard.board_arm_inhibit = inhibited;
        let total_inhibit = guard.mux.is_armed() || guard.board_arm_inhibit;
        guard.endpoint.note_scan_inhibit(total_inhibit, now_mcu_us);
    });
}

/// Steps [`CommandMux`] (and, for `Biped`/`Quadruped`, its paired [`LeggedPostureSupervisor`])
/// via [`bbcore::reflex::step_inputs_with_legged`] with the newest companion command and at most
/// one pending one-shot [`NetworkArmRequest`], applying supervisor fault/idle disarms BEFORE
/// updating RC bus-scan inhibit and returning `(mux_output, legged_output, configured_domain,
/// to_mcu_failsafe_count, arm_blockers, arm_outcome)`.
#[must_use]
pub fn step_mux(
    latest_cmd: Option<(u64, CompanionCommand)>,
    latest_arm: Option<(u64, NetworkArmRequest)>,
    joint_telemetry: Option<&JointBusTelemetry>,
    vehicle_stationary: bool,
    now_mcu_us: u64,
) -> (
    MuxOutput,
    Option<LeggedSupervisorOutput>,
    Option<VehicleDomain>,
    u32,
    u16,
    Option<Result<(), NetworkArmReject>>,
) {
    let empty_telem = JointBusTelemetry::empty();
    let telem = joint_telemetry.unwrap_or(&empty_telem);
    RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        let RcSharedState {
            endpoint,
            mux,
            legged_supervisor,
            board_arm_inhibit,
            ..
        } = &mut *guard;
        let step = bbcore::reflex::step_inputs_with_legged(
            mux,
            core::iter::empty(),
            latest_cmd,
            latest_arm,
            legged_supervisor.as_mut().map(|sup| (sup, telem)),
            now_mcu_us,
        );
        let arm_blockers = mux.arm_blockers(now_mcu_us, vehicle_stationary);
        let total_inhibit = mux.is_armed() || *board_arm_inhibit;
        endpoint.note_scan_inhibit(total_inhibit, now_mcu_us);
        (
            step.mux_out,
            step.legged,
            mux.domain(),
            mux.transitions().to_mcu_failsafe,
            arm_blockers,
            step.arm_outcome,
        )
    })
}

/// Configures [`RC_STATE`]'s receiver endpoint from the persisted [`RcReceiverMode`] parameter at
/// boot (preserving the already-installed [`CommandMux`]) and returns the initial [`RcPhysicalBus`]
/// to bring up on `USART6`.
pub fn configure_rc_endpoint(mode: RcReceiverMode) -> RcPhysicalBus {
    let endpoint = match mode {
        RcReceiverMode::Auto => McuRcEndpoint::new_auto(),
        RcReceiverMode::GhstHalfDuplex => McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplex),
        RcReceiverMode::CrsfFullDuplex => McuRcEndpoint::new_fixed(RcPhysicalBus::CrsfFullDuplex),
        RcReceiverMode::GhstHalfDuplexSwapped => {
            McuRcEndpoint::new_fixed(RcPhysicalBus::GhstHalfDuplexSwapped)
        }
    };
    let initial_bus = endpoint.active_bus();
    RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        guard.endpoint = endpoint;
        guard.ever_published_healthy = false;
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

/// Evaluates `Auto` bus scan dwell (`250 ms`) and lock-loss silence (`> 1_000 ms`) timers while
/// inhibiting unlock/switching whenever `mux.is_armed() || board_arm_inhibit`.
#[must_use]
pub fn poll_rc_bus_switch(now_mcu_us: u64) -> Option<RcPhysicalBus> {
    let (switched, wake_mux) = RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        let inhibited = guard.mux.is_armed() || guard.board_arm_inhibit;
        let prev_proto = guard.endpoint.active_bus().protocol();
        let switched = guard.endpoint.poll_bus_switch(now_mcu_us, inhibited);
        let mut wake = false;
        if switched.is_some() && guard.ever_published_healthy {
            guard.mux.update_crsf(
                RcMuxSnapshot::disconnect(prev_proto, now_mcu_us)
                    .to_crsf_input(&RcChannelMap::AETR_DEFAULT),
            );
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

/// Ingests received `420,000`-baud `USART6` bytes stamped at `rx_mcu_us`, applying every decoded
/// [`RcMuxSnapshot`] directly to [`CommandMux::update_crsf`] in wire arrival order and signalling
/// [`RC_MUX_WAKE`] whenever at least one snapshot was emitted.
pub fn ingest_rc_rx_chunk(rx_mcu_us: u64, bytes: &[u8]) -> RcRxStep {
    let (step, wake_mux, watch_snap) = RC_STATE.lock(|cell| {
        let mut guard = cell.borrow_mut();
        let RcSharedState {
            endpoint,
            mux,
            board_arm_inhibit,
            ever_published_healthy,
            ..
        } = &mut *guard;
        let step = endpoint.ingest_rx_bytes(rx_mcu_us, bytes, |snap| {
            // shortcut: firmware projects RC channels with RcChannelMap::AETR_DEFAULT, load custom channel map and switch thresholds from ParamBlock once a companion/GCS parameter provisioning path exists
            mux.update_crsf(snap.to_crsf_input(&RcChannelMap::AETR_DEFAULT));
        });
        let total_inhibit = mux.is_armed() || *board_arm_inhibit;
        endpoint.note_scan_inhibit(total_inhibit, rx_mcu_us);
        let watch_snap = step.last_snapshot();
        if let Some(last) = watch_snap {
            *ever_published_healthy = last.link_quality > 0;
        }
        (step, step.emitted_any(), watch_snap)
    });
    if let Some(snapshot) = watch_snap {
        RC_SNAPSHOT_WATCH.sender().send(snapshot);
    }
    if wake_mux {
        RC_MUX_WAKE.signal(());
    }
    step
}
