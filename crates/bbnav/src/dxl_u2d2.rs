// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Opt-in single-process Linux `U2D2` (`FT232H`) `100 Hz` `Biped` `JointBus` runner paired with
//! unmodified [`bbcore::step_legged_reflex`] (`LeggedPostureSupervisor`), Linux FTDI
//! `latency_timer = 1 ms` enforcement, and `XL430-W250-T` voltage/temperature telemetry fusion
//! (`openspec` capability `dxl-bus`).
//!
//! Safety-path contract (`.agents/rules/safety-path.md`, `#216`):
//! - Disarmed startup, passive soak, and inactive joints stay torque-off (`Torque Enable = 0`).
//! - From active `U2D2` control, a remote `ARK FPV` armed-to-disarmed report blocks further
//!   motion targets immediately and routes through the local companion `Disarm` stop path
//!   (`CompanionMode::Disarmed`, without synthetic local RC-low, premature local mux disarm, or a
//!   second trajectory/timer) into `bbcore::step_legged_reflex`'s `700 ms` `P1_CROUCH_SAFE` cosine
//!   descent -> `Torque Enable = 0` -> local disarm requiring a fresh arm cycle.
//! - Real local RC-low or an already disarmed local mux retains `T0` same-tick `TorqueOff` in
//!   every phase.
//! - The same active stop applies to `>= 300 ms` `U2D2` `Walk` silence, `bblink`
//!   unavailable/disconnect, `Disarm`, `CrouchSafe`/`Hold`, `ARK FPV` `DirectCrsfOverride`,
//!   `UART7` trunk timeout/reboot, rail `<= 10_200 mV` (including no replies -> `0 mV`), and
//!   bounded clean `SIGINT`/`SIGTERM` shutdown.
//! - Disabling torque (`Torque Enable = 0`) does not establish measured zero electrical draw, and
//!   an unhandled `kill -9 bbnav`, CM5 kernel freeze, or USB disconnect is assumed to leave `XL430`
//!   servos holding their last `Goal Position` until the physical `11.1 V` hub switch is cut.

use std::fmt;
use std::path::{Path, PathBuf};
use std::time::Duration;

use bbcore::{
    CommandMux, CrsfInput, JointAxisTarget, JointBusCommand, JointBusTelemetry, JointOutputMode,
    LEGGED_STATIONARY_JOINT_VEL_RAD_S, LEGGED_STATIONARY_MAX_AGE_US, LeggedPosturePhase,
    LeggedPostureSupervisor, LeggedReflexStep, LeggedSupervisorConfig, NetworkArmRequest,
    PHONEBOT_3S_VBUS_CUTOFF_MV, RcLinkStatsTimeout, RcPolicy, step_legged_reflex,
};
use bbdxl::{
    DXL_MAX_FRAME_LEN, DxlRxSource, DxlStatusParser, Xl430TelemetrySyncReadResult,
    collect_xl430_telemetry_sync_read, drain_stale_rx, encode_sync_read_present_telemetry,
    encode_sync_write_goal_position, encode_sync_write_torque_enable, plan_xl430_writes,
};
use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, JointTelemetry, LeggedJointTargets,
    MAX_JOINTS, ParamLoadStatus, VehicleDomain,
};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::{Instant, MissedTickBehavior};

use crate::trunk::{
    CompanionTrunkHandle, JointClockDomain, JointTelemetryTap, LinkHealthState,
    StagedCommandSnapshot, TrunkCommandHandle, TrunkStateObservation,
};

/// Gate-1 PhoneBot 13-DoF Biped servo count (`IDs 1..=13`).
pub const BIPED_SERVO_COUNT: usize = 13;

/// Gate-1 PhoneBot 13-DoF Biped DYNAMIXEL servo IDs (`1..=13`).
pub const BIPED_SERVO_IDS: [u8; BIPED_SERVO_COUNT] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];

/// Gate-1 PhoneBot 13-DoF active joint mask (`0x1FFF`).
pub const BIPED_JOINT_MASK: u16 = 0x1FFF;

/// Single-process Linux `U2D2` `JointBus` cycle period (`10_000 us` = `100 Hz`).
pub const DXL_U2D2_PERIOD_US: u64 = 10_000;

/// Bounded `Sync Read` response collection window inside each `10 ms` `U2D2` cycle (`6_000 us`).
pub const DXL_U2D2_RX_DEADLINE_US: u64 = 6_000;

/// Bounded serial TX write timeout for one `U2D2` frame (`2_000 us`).
pub const DXL_U2D2_TX_TIMEOUT_US: u64 = 2_000;

/// Bounded graceful shutdown timeout (`1_200_000 us` = `1.2 s`) allowing a full `700 ms`
/// `P1_CROUCH_SAFE` cosine descent plus final `Torque Enable = 0` wire write.
pub const DXL_U2D2_SHUTDOWN_TIMEOUT_US: u64 = 1_200_000;

/// Maximum bounded retries for transmitting the final `Torque Enable = 0` frame during shutdown.
pub const DXL_U2D2_SHUTDOWN_DISABLE_MAX_RETRIES: u8 = 5;

/// Linux sysfs root where `ftdi_sio` exposes `latency_timer` for `/dev/ttyUSB*` devices.
pub const LINUX_FTDI_SYSFS_ROOT: &str = "/sys/bus/usb-serial/devices";

/// Required FTDI USB serial `latency_timer` (`1 ms`) for `100 Hz` `U2D2` operation.
pub const FTDI_REQUIRED_LATENCY_MS: u8 = 1;

/// Errors produced when validating Linux FTDI latency, opening the `U2D2` port, or running I/O.
#[derive(Debug)]
pub enum U2d2Error {
    UnsupportedPlatform,
    InvalidDevicePath(String),
    LatencyTimerMissing {
        dev_path: String,
        sysfs_path: PathBuf,
        reason: String,
    },
    LatencyTimerInvalid {
        sysfs_path: PathBuf,
        value: String,
    },
    LatencyTimerWriteFailed {
        sysfs_path: PathBuf,
        current_ms: u16,
        reason: String,
    },
    LatencyTimerVerifyFailed {
        sysfs_path: PathBuf,
        observed_ms: u16,
    },
    SerialOpen(tokio_serial::Error),
    Io(std::io::Error),
    ShutdownDisableFailed {
        attempts: u8,
        last_error: String,
    },
    ShutdownTimeout,
    TaskPanicked,
}

impl fmt::Display for U2d2Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedPlatform => write!(
                f,
                "--dxl-serial U2D2 runner requires Linux (/sys/bus/usb-serial/devices/*/latency_timer)"
            ),
            Self::InvalidDevicePath(msg) => write!(f, "invalid --dxl-serial path: {msg}"),
            Self::LatencyTimerMissing {
                dev_path,
                sysfs_path,
                reason,
            } => write!(
                f,
                "cannot read FTDI latency_timer for '{dev_path}' at '{}': {reason} (expected FTDI U2D2 /dev/ttyUSB*)",
                sysfs_path.display()
            ),
            Self::LatencyTimerInvalid { sysfs_path, value } => write!(
                f,
                "invalid FTDI latency_timer value '{}' at '{}' (expected integer >= 1)",
                value,
                sysfs_path.display()
            ),
            Self::LatencyTimerWriteFailed {
                sysfs_path,
                current_ms,
                reason,
            } => write!(
                f,
                "FTDI latency_timer at '{}' is {} ms (must be 1 ms) and write failed ({reason}); install udev rule: ACTION==\"add\", SUBSYSTEM==\"usb-serial\", DRIVER==\"ftdi_sio\", ATTR{{latency_timer}}=\"1\"",
                sysfs_path.display(),
                current_ms
            ),
            Self::LatencyTimerVerifyFailed {
                sysfs_path,
                observed_ms,
            } => write!(
                f,
                "FTDI latency_timer at '{}' read back {} ms after setting 1 ms",
                sysfs_path.display(),
                observed_ms
            ),
            Self::SerialOpen(err) => write!(f, "U2D2 serial open failed: {err}"),
            Self::Io(err) => write!(f, "U2D2 serial I/O error: {err}"),
            Self::ShutdownDisableFailed {
                attempts,
                last_error,
            } => write!(
                f,
                "U2D2 shutdown failed to transmit Torque Enable = 0 after {attempts} attempt(s): {last_error}"
            ),
            Self::ShutdownTimeout => write!(
                f,
                "U2D2 graceful shutdown timed out after {DXL_U2D2_SHUTDOWN_TIMEOUT_US} us before confirming Torque Enable = 0"
            ),
            Self::TaskPanicked => write!(f, "U2D2 JointBus task panicked"),
        }
    }
}

impl std::error::Error for U2d2Error {}

fn parse_latency_timer_ms(sysfs_path: &Path, raw: &str) -> Result<u16, U2d2Error> {
    let trimmed = raw.trim();
    let parsed = trimmed
        .parse::<u16>()
        .map_err(|_| U2d2Error::LatencyTimerInvalid {
            sysfs_path: sysfs_path.to_path_buf(),
            value: trimmed.to_string(),
        })?;
    if parsed == 0 {
        return Err(U2d2Error::LatencyTimerInvalid {
            sysfs_path: sysfs_path.to_path_buf(),
            value: trimmed.to_string(),
        });
    }
    Ok(parsed)
}

/// Resolves `dev_path` (including symlinks such as `/dev/serial/by-id/...`) and verifies or sets
/// `<sysfs_root>/<tty_name>/latency_timer` to `1 ms` fail-closed.
///
/// - Accepts an existing `1 ms` timer read-only without requiring write permission.
/// - When `> 1 ms`, writes `"1\n"` and reads back `1 ms`, failing closed on write error or
///   mismatch.
/// - Rejects missing, unreadable, zero, or non-numeric values before the bus loop or `.mcap`
///   recorder starts.
pub fn verify_or_set_ftdi_latency_timer(
    dev_path: &Path,
    sysfs_root: &Path,
) -> Result<u8, U2d2Error> {
    let dev_str = dev_path.to_string_lossy();
    if dev_str.trim().is_empty() {
        return Err(U2d2Error::InvalidDevicePath(
            "device path must not be empty".to_string(),
        ));
    }
    let canonical = std::fs::canonicalize(dev_path).map_err(|e| {
        U2d2Error::InvalidDevicePath(format!("cannot resolve '{}': {e}", dev_path.display()))
    })?;
    let Some(tty_name) = canonical.file_name() else {
        return Err(U2d2Error::InvalidDevicePath(format!(
            "resolved path '{}' has no tty device name",
            canonical.display()
        )));
    };
    let sysfs_path = sysfs_root.join(tty_name).join("latency_timer");
    let raw = std::fs::read_to_string(&sysfs_path).map_err(|e| U2d2Error::LatencyTimerMissing {
        dev_path: dev_str.clone().into_owned(),
        sysfs_path: sysfs_path.clone(),
        reason: e.to_string(),
    })?;
    let current_ms = parse_latency_timer_ms(&sysfs_path, &raw)?;
    if current_ms == u16::from(FTDI_REQUIRED_LATENCY_MS) {
        return Ok(FTDI_REQUIRED_LATENCY_MS);
    }

    std::fs::write(&sysfs_path, b"1\n").map_err(|e| U2d2Error::LatencyTimerWriteFailed {
        sysfs_path: sysfs_path.clone(),
        current_ms,
        reason: e.to_string(),
    })?;
    let verify_raw =
        std::fs::read_to_string(&sysfs_path).map_err(|e| U2d2Error::LatencyTimerMissing {
            dev_path: dev_str.into_owned(),
            sysfs_path: sysfs_path.clone(),
            reason: e.to_string(),
        })?;
    let observed_ms = parse_latency_timer_ms(&sysfs_path, &verify_raw)?;
    if observed_ms != u16::from(FTDI_REQUIRED_LATENCY_MS) {
        return Err(U2d2Error::LatencyTimerVerifyFailed {
            sysfs_path,
            observed_ms,
        });
    }
    Ok(FTDI_REQUIRED_LATENCY_MS)
}

/// Builds a validated `2,000,000` bps `8N1` `FlowControl::None` [`tokio_serial::SerialPortBuilder`]
/// for the ROBOTIS `U2D2` half-duplex USB serial adapter.
#[must_use]
pub fn build_u2d2_serial_port_builder(path: &str) -> tokio_serial::SerialPortBuilder {
    tokio_serial::new(path, bbdxl::DXL_BAUDRATE_2M)
        .data_bits(tokio_serial::DataBits::Eight)
        .parity(tokio_serial::Parity::None)
        .stop_bits(tokio_serial::StopBits::One)
        .flow_control(tokio_serial::FlowControl::None)
}

/// Verifies/enforces Linux FTDI `latency_timer = 1 ms` and opens the `U2D2` port at
/// `2,000,000` bps `8N1` (`FlowControl::None`, exclusive Unix lock). Fails closed on non-Linux.
pub fn open_u2d2_serial(path: &str) -> Result<(tokio_serial::SerialStream, u8), U2d2Error> {
    #[cfg(not(target_os = "linux"))]
    {
        let _ = path;
        Err(U2d2Error::UnsupportedPlatform)
    }
    #[cfg(target_os = "linux")]
    {
        let latency_ms =
            verify_or_set_ftdi_latency_timer(Path::new(path), Path::new(LINUX_FTDI_SYSFS_ROOT))?;
        let builder = build_u2d2_serial_port_builder(path);
        let mut stream =
            tokio_serial::SerialStream::open(&builder).map_err(U2d2Error::SerialOpen)?;
        stream.set_exclusive(true).map_err(U2d2Error::SerialOpen)?;
        Ok((stream, latency_ms))
    }
}

/// Maps a [`LeggedPosturePhase`] onto a stable lowercase label for `/joint/telemetry` recordings.
#[must_use]
pub const fn supervisor_phase_label(phase: LeggedPosturePhase) -> &'static str {
    match phase {
        LeggedPosturePhase::Disarmed => "disarmed",
        LeggedPosturePhase::ArmedIdle => "armed_idle",
        LeggedPosturePhase::Standing => "standing",
        LeggedPosturePhase::CompanionActive => "companion_active",
        LeggedPosturePhase::Crouching { .. } => "crouching",
        LeggedPosturePhase::FaultLatchedTorqueOff => "fault_latched_torque_off",
    }
}

/// Converts a 13-servo [`Xl430TelemetrySyncReadResult`] stamped at `sample_companion_us` into a
/// `16`-axis [`JointBusTelemetry`] (rail 0 = current cycle's minimum valid response, `0 mV` if none
/// responded; missing/invalid IDs carry `DXL_FAULT_TIMEOUT_BIT`).
#[must_use]
pub fn xl430_read_to_joint_bus_telemetry(
    sample_companion_us: u64,
    read: &Xl430TelemetrySyncReadResult<BIPED_SERVO_COUNT>,
) -> JointBusTelemetry {
    let mut pos_rad = [0.0f32; MAX_JOINTS];
    let mut vel_rad_s = [0.0f32; MAX_JOINTS];
    let mut temp_c = [0i8; MAX_JOINTS];
    let mut fault = [0u8; MAX_JOINTS];
    pos_rad[..BIPED_SERVO_COUNT].copy_from_slice(&read.pos_rad[..BIPED_SERVO_COUNT]);
    vel_rad_s[..BIPED_SERVO_COUNT].copy_from_slice(&read.vel_rad_s[..BIPED_SERVO_COUNT]);
    temp_c[..BIPED_SERVO_COUNT].copy_from_slice(&read.temp_c[..BIPED_SERVO_COUNT]);
    fault[..BIPED_SERVO_COUNT].copy_from_slice(&read.fault[..BIPED_SERVO_COUNT]);
    JointBusTelemetry {
        uptime_us: sample_companion_us,
        active_mask: read.seen_mask & BIPED_JOINT_MASK,
        pos_rad,
        vel_rad_s,
        trq_nm: [0.0; MAX_JOINTS],
        vbus_mv: [read.min_seen_vbus_mv(), 0],
        temp_c,
        fault,
    }
}

/// Converts [`JointBusTelemetry`] into Wire v7 [`JointTelemetry`] (`kp_scale`/`kd_scale` zeroed for
/// `XL430` position servos) for local `PolicySupervisor` consumption.
#[must_use]
pub fn joint_bus_to_wire_telemetry(telem: &JointBusTelemetry) -> Option<JointTelemetry> {
    JointTelemetry::from_physical(
        telem.uptime_us,
        telem.active_mask,
        &telem.pos_rad,
        &telem.vel_rad_s,
        &telem.trq_nm,
        &[0.0; MAX_JOINTS],
        &[0.0; MAX_JOINTS],
        telem.vbus_mv,
        telem.temp_c,
        telem.fault,
    )
}

/// Pure deterministic single-process `Biped` `U2D2` safety controller wrapping unmodified
/// [`bbcore::CommandMux`] (`VehicleDomain::Biped`, `RcPolicy::Optional`) and
/// [`bbcore::LeggedPostureSupervisor`] via [`bbcore::step_legged_reflex`].
pub struct BipedU2d2Controller {
    local_mux: CommandMux,
    supervisor: LeggedPostureSupervisor,
    cmd_seq: u32,
    arm_seq: u32,
    observed_boot_epoch: Option<u64>,
    observed_clock_lock_epoch: Option<u64>,
    seen_clean_ark_disarm: bool,
    local_mux_primed_disarm: bool,
    shutdown_requested: bool,
    consumed_ark_stop_seq: u64,
    consumed_disarm_stop_seq: u64,
    consumed_posture_stop_seq: u64,
    enabled_axis_mask: u16,
    active_target_expires_at_us: Option<u64>,
    last_valid_target_producer_us: u64,
    last_valid_target_source_age_us: u64,
}

impl Default for BipedU2d2Controller {
    fn default() -> Self {
        Self::new()
    }
}

impl BipedU2d2Controller {
    /// Creates a new disarmed `Biped` controller with `LeggedSupervisorConfig::phonebot_biped_default()`.
    #[must_use]
    pub fn new() -> Self {
        Self::with_config(LeggedSupervisorConfig::phonebot_biped_default())
    }

    /// Creates a new disarmed `Biped` controller with a validated [`LeggedSupervisorConfig`].
    #[must_use]
    pub fn with_config(cfg: LeggedSupervisorConfig) -> Self {
        Self {
            local_mux: CommandMux::with_rc_policy(VehicleDomain::Biped, RcPolicy::Optional),
            supervisor: LeggedPostureSupervisor::new(cfg),
            cmd_seq: 0,
            arm_seq: 0,
            observed_boot_epoch: None,
            observed_clock_lock_epoch: None,
            seen_clean_ark_disarm: false,
            local_mux_primed_disarm: false,
            shutdown_requested: false,
            consumed_ark_stop_seq: 0,
            consumed_disarm_stop_seq: 0,
            consumed_posture_stop_seq: 0,
            enabled_axis_mask: 0,
            active_target_expires_at_us: None,
            last_valid_target_producer_us: 0,
            last_valid_target_source_age_us: 0,
        }
    }

    /// Synchronizes the controller's crouch-eligible axis subset with the mask actually validated
    /// by the `XL430` planner and confirmed enabled on the bus.
    pub fn record_bus_confirmed_enabled_mask(&mut self, mask: u16) {
        self.enabled_axis_mask = mask & self.supervisor.config().joint_mask();
    }

    /// Requests graceful shutdown (`SIGINT`/`SIGTERM`), blocking new motion targets immediately
    /// and driving any active posture through `700 ms` `P1_CROUCH_SAFE` -> `Torque Enable = 0`.
    pub fn request_shutdown(&mut self) {
        self.shutdown_requested = true;
    }

    #[inline]
    #[must_use]
    pub const fn shutdown_requested(&self) -> bool {
        self.shutdown_requested
    }

    #[inline]
    #[must_use]
    pub const fn phase(&self) -> LeggedPosturePhase {
        self.supervisor.phase()
    }

    #[inline]
    #[must_use]
    pub fn is_local_armed(&self) -> bool {
        self.local_mux.is_armed()
    }

    #[inline]
    #[must_use]
    pub const fn vbus_cutoff_latched(&self) -> bool {
        self.supervisor.vbus_cutoff_latched()
    }

    /// Returns `true` when the local mux is disarmed and the supervisor is settled in a torque-off
    /// phase (`Disarmed` or `FaultLatchedTorqueOff`).
    #[inline]
    #[must_use]
    pub fn is_shutdown_settled(&self) -> bool {
        !self.local_mux.is_armed()
            && matches!(
                self.supervisor.phase(),
                LeggedPosturePhase::Disarmed | LeggedPosturePhase::FaultLatchedTorqueOff
            )
    }

    fn next_cmd(
        &mut self,
        producer_us: u64,
        source_age_us: u64,
        mode: CompanionMode,
    ) -> CompanionCommand {
        self.cmd_seq = self.cmd_seq.wrapping_add(1);
        if self.cmd_seq == 0 {
            self.cmd_seq = 1;
        }
        CompanionCommand {
            seq: self.cmd_seq,
            mcu_session_nonce: 1,
            producer_mcu_us: producer_us,
            source_age_us,
            mode,
        }
    }

    fn apply_enabled_axis_mask(&mut self, step: &mut LeggedReflexStep) {
        let bus_cmd = &mut step.supervisor_out.command;
        if bus_cmd.mode == JointOutputMode::TorqueOff {
            self.enabled_axis_mask = 0;
            return;
        }
        match step.supervisor_out.phase {
            LeggedPosturePhase::Standing | LeggedPosturePhase::CompanionActive => {
                self.enabled_axis_mask =
                    bus_cmd.active_mask & self.supervisor.config().joint_mask();
            }
            LeggedPosturePhase::Crouching { .. } => {
                let keep_mask = bus_cmd.active_mask & self.enabled_axis_mask;
                if keep_mask == 0 {
                    *bus_cmd = JointBusCommand::torque_off();
                } else {
                    bus_cmd.active_mask = keep_mask;
                    for (i, target) in bus_cmd.targets.iter_mut().enumerate().take(MAX_JOINTS) {
                        if (keep_mask & (1u16 << i)) == 0 {
                            *target = JointAxisTarget::ZERO;
                        }
                    }
                }
            }
            LeggedPosturePhase::Disarmed
            | LeggedPosturePhase::ArmedIdle
            | LeggedPosturePhase::FaultLatchedTorqueOff => {
                self.enabled_axis_mask = 0;
            }
        }
    }

    fn next_arm_seq(&mut self) -> u32 {
        self.arm_seq = self.arm_seq.wrapping_add(1);
        if self.arm_seq == 0 {
            self.arm_seq = 1;
        }
        self.arm_seq
    }

    /// Evaluates one `100 Hz` deterministic step fusing `ARK FPV` [`TrunkStateObservation`],
    /// optional [`StagedCommandSnapshot`], and current-cycle local `XL430` [`JointBusTelemetry`]
    /// through unmodified [`bbcore::step_legged_reflex`].
    ///
    /// `real_local_rc_low` is reserved exclusively for a real local RC arm-low signal (preserving
    /// Row `T0` same-tick `TorqueOff` in every phase) and is NEVER synthesized from remote
    /// `McuTelemetry.armed == false`.
    pub fn step(
        &mut self,
        now_us: u64,
        obs: &TrunkStateObservation,
        staged: Option<StagedCommandSnapshot>,
        joint_telem: &JointBusTelemetry,
        real_local_rc_low: bool,
    ) -> LeggedReflexStep {
        let boot_changed = self
            .observed_boot_epoch
            .is_some_and(|prev| prev != obs.boot_session_epoch);
        self.observed_boot_epoch = Some(obs.boot_session_epoch);
        let lock_epoch_changed = self
            .observed_clock_lock_epoch
            .is_some_and(|prev| prev != obs.clock_lock_epoch);
        self.observed_clock_lock_epoch = Some(obs.clock_lock_epoch);

        let latched_ark_stop = obs.ark_stop_event_seq != self.consumed_ark_stop_seq;
        let latched_disarm_stop = obs.local_disarm_stop_seq != self.consumed_disarm_stop_seq;
        let latched_posture_stop = obs.local_posture_stop_seq != self.consumed_posture_stop_seq;
        self.consumed_ark_stop_seq = obs.ark_stop_event_seq;
        self.consumed_disarm_stop_seq = obs.local_disarm_stop_seq;
        self.consumed_posture_stop_seq = obs.local_posture_stop_seq;

        if real_local_rc_low {
            self.seen_clean_ark_disarm = false;
            self.local_mux_primed_disarm = false;
            self.enabled_axis_mask = 0;
            self.active_target_expires_at_us = None;
            self.local_mux.update_crsf(CrsfInput {
                last_frame_us: now_us,
                last_link_stats_us: now_us,
                link_stats_timeout: RcLinkStatsTimeout::Standard150Ms,
                link_quality: 100,
                arm_switch_active: false,
                override_switch_active: false,
                aux_posture_stand: false,
                roll_norm: 0.0,
                pitch_norm: 0.0,
                yaw_norm: 0.0,
                throttle_norm: 0.0,
            });
            let mut step = step_legged_reflex(
                &mut self.local_mux,
                &mut self.supervisor,
                joint_telem,
                now_us,
            );
            self.apply_enabled_axis_mask(&mut step);
            return step;
        }

        let staged_same_boot = staged.filter(|s| {
            s.boot_session_epoch
                .is_none_or(|epoch| epoch == obs.boot_session_epoch)
        });
        let staged_expired = staged_same_boot
            .is_some_and(|s| s.expires_at_companion_us.is_some_and(|exp| now_us >= exp));
        let valid_staged = if staged_expired {
            None
        } else {
            staged_same_boot
        };
        let retained_target_expired = self.local_mux.is_armed()
            && valid_staged.is_none()
            && self
                .active_target_expires_at_us
                .is_some_and(|exp| now_us >= exp);
        let target_expired = staged_expired || retained_target_expired;
        let walk_still_live = obs.walk_liveness_deadline_us.is_some_and(|dl| now_us < dl);
        let walk_bridge_hold = self.local_mux.is_armed() && target_expired && walk_still_live;
        let expired_without_live_walk = target_expired && !walk_still_live;

        let trunk_healthy = obs.health.state == LinkHealthState::Healthy
            && obs.health.clock_locked
            && !obs.health.transport_closed
            && !boot_changed;
        let ark_loaded_biped = matches!(
            obs.telemetry,
            Some((t, _)) if t.param_status == ParamLoadStatus::Loaded && t.domain == Some(VehicleDomain::Biped)
        );
        let valid_ark_biped =
            trunk_healthy && obs.telemetry_in_current_lock_session && ark_loaded_biped;
        let ark_override = valid_ark_biped
            && obs
                .telemetry
                .is_some_and(|(t, _)| t.active_authority == ControlAuthority::DirectCrsfOverride);
        let ark_failsafe = valid_ark_biped
            && obs
                .telemetry
                .is_some_and(|(t, _)| t.active_authority == ControlAuthority::McuFailsafe);
        let ark_armed = valid_ark_biped && obs.telemetry.is_some_and(|(t, _)| t.armed);
        let ark_disarmed_clean = valid_ark_biped
            && !ark_override
            && !ark_failsafe
            && obs.telemetry.is_some_and(|(t, _)| !t.armed);
        let vbus_healthy = joint_telem.vbus_mv[0] > PHONEBOT_3S_VBUS_CUTOFF_MV;

        // Session loss/change (including clock-lock epoch relock), override/failsafe, or any
        // latched ARK stop invalidates prior disarm permission until a fresh explicit valid
        // disarmed Biped observation is received in the current clock-lock session.
        if !valid_ark_biped
            || lock_epoch_changed
            || ark_override
            || ark_failsafe
            || latched_ark_stop
        {
            self.seen_clean_ark_disarm = false;
        }

        let in_active_control = self.local_mux.is_armed()
            && matches!(
                self.supervisor.phase(),
                LeggedPosturePhase::Standing
                    | LeggedPosturePhase::CompanionActive
                    | LeggedPosturePhase::Crouching { .. }
            );
        let in_locked_crouch = matches!(
            self.supervisor.phase(),
            LeggedPosturePhase::Crouching {
                lock_until_disarm: true,
                ..
            }
        );

        let active_stop_trigger = self.shutdown_requested
            || in_locked_crouch
            || lock_epoch_changed
            || !ark_armed
            || ark_override
            || ark_failsafe
            || latched_ark_stop
            || latched_disarm_stop
            || expired_without_live_walk
            || matches!(valid_staged.map(|s| s.mode), Some(CompanionMode::Disarmed))
            || (in_active_control
                && (latched_posture_stop
                    || matches!(
                        valid_staged.map(|s| s.mode),
                        Some(CompanionMode::BellyFlopPerch | CompanionMode::HoldPosition)
                    )));

        if !self.local_mux.is_armed() {
            self.active_target_expires_at_us = None;
            if ark_disarmed_clean {
                self.seen_clean_ark_disarm = true;
            }

            let neutral_staged = matches!(
                valid_staged.map(|s| s.mode),
                None | Some(CompanionMode::BellyFlopPerch | CompanionMode::HoldPosition)
            );
            let joints_stationary = joint_telem.is_stationary(
                BIPED_JOINT_MASK,
                LEGGED_STATIONARY_JOINT_VEL_RAD_S,
                now_us,
                LEGGED_STATIONARY_MAX_AGE_US,
            );
            let can_arm = self.local_mux_primed_disarm
                && self.seen_clean_ark_disarm
                && !active_stop_trigger
                && vbus_healthy
                && !self.supervisor.vbus_cutoff_latched()
                && neutral_staged
                && joints_stationary;

            if can_arm {
                let neutral = self.next_cmd(now_us, 0, CompanionMode::BellyFlopPerch);
                self.local_mux.update_companion_command(now_us, neutral);
                let arm_req = NetworkArmRequest {
                    seq: self.next_arm_seq(),
                    timestamp_us: now_us,
                    clock_locked: true,
                    vehicle_stationary: true,
                };
                if self
                    .local_mux
                    .request_network_arm_at(now_us, now_us, arm_req)
                    .is_ok()
                {
                    self.seen_clean_ark_disarm = false;
                    self.local_mux_primed_disarm = false;
                }
            } else {
                let disarm_cmd = self.next_cmd(now_us, 0, CompanionMode::Disarmed);
                self.local_mux.update_companion_command(now_us, disarm_cmd);
                self.local_mux_primed_disarm = true;
            }

            let mut step = step_legged_reflex(
                &mut self.local_mux,
                &mut self.supervisor,
                joint_telem,
                now_us,
            );
            self.apply_enabled_axis_mask(&mut step);
            return step;
        }

        // Local mux is armed: route every active-stop trigger through local companion `Disarm`
        // (blocking new motion targets immediately and letting `step_legged_reflex` run the
        // existing 700 ms `P1_CROUCH_SAFE` cosine descent -> `Torque Enable = 0` -> local disarm).
        if active_stop_trigger {
            self.active_target_expires_at_us = None;
            let stop_cmd = self.next_cmd(now_us, 0, CompanionMode::Disarmed);
            self.local_mux.update_companion_command(now_us, stop_cmd);
        } else if walk_bridge_hold {
            // An individual older Walk target expired, but a timely fresh Walk velocity already
            // extended live Walk liveness before the next 50 Hz policy tick: hold current measured
            // joint positions (never extending the expired target and preserving the prior
            // producer timestamp so the 200 ms watchdog still enforces policy liveness).
            if self.enabled_axis_mask != 0 {
                if let Some(hold_targets) = LeggedJointTargets::from_physical(
                    self.enabled_axis_mask,
                    &joint_telem.pos_rad,
                    &[0.0; MAX_JOINTS],
                    &[0.0; MAX_JOINTS],
                    &[1.0; MAX_JOINTS],
                    &[1.0; MAX_JOINTS],
                ) {
                    let producer_us = self.last_valid_target_producer_us.min(now_us);
                    let cmd = self.next_cmd(
                        producer_us,
                        self.last_valid_target_source_age_us,
                        CompanionMode::LeggedJointTargets(hold_targets),
                    );
                    self.local_mux.update_companion_command(now_us, cmd);
                } else {
                    self.active_target_expires_at_us = None;
                    let stop_cmd = self.next_cmd(now_us, 0, CompanionMode::Disarmed);
                    self.local_mux.update_companion_command(now_us, stop_cmd);
                }
            } else {
                let idle_cmd = self.next_cmd(now_us, 0, CompanionMode::BellyFlopPerch);
                self.local_mux.update_companion_command(now_us, idle_cmd);
            }
        } else if let Some(staged_cmd) = valid_staged {
            let producer_us = staged_cmd.staged_at_companion_us.min(now_us);
            let source_age_us = producer_us.saturating_sub(staged_cmd.source_companion_us);
            self.active_target_expires_at_us = staged_cmd.expires_at_companion_us;
            self.last_valid_target_producer_us = producer_us;
            self.last_valid_target_source_age_us = source_age_us;
            let cmd = self.next_cmd(producer_us, source_age_us, staged_cmd.mode);
            self.local_mux.update_companion_command(now_us, cmd);
        } else if self.supervisor.phase() == LeggedPosturePhase::ArmedIdle {
            // Keep ArmedIdle alive (torque-off, subject to CommandMux's 10 s idle auto-disarm)
            // while waiting for Stand/Walk targets; if already CompanionActive and staging clears,
            // withhold commands so `COMPANION_TIMEOUT_US` or retained target expiry trips stop.
            self.active_target_expires_at_us = None;
            let idle_cmd = self.next_cmd(now_us, 0, CompanionMode::BellyFlopPerch);
            self.local_mux.update_companion_command(now_us, idle_cmd);
        }

        let mut step = step_legged_reflex(
            &mut self.local_mux,
            &mut self.supervisor,
            joint_telem,
            now_us,
        );
        self.apply_enabled_axis_mask(&mut step);
        step
    }
}

struct TokioDxlRxSource<'a, R> {
    reader: &'a mut R,
    cmd: &'a TrunkCommandHandle,
}

impl<R: AsyncRead + Unpin> DxlRxSource for TokioDxlRxSource<'_, R> {
    type Error = std::io::Error;

    fn now_us(&self) -> u64 {
        self.cmd.now_companion_us()
    }

    fn try_drain_rx(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        let mut read_buf = tokio::io::ReadBuf::new(buf);
        let waker = std::task::Waker::noop();
        let mut cx = std::task::Context::from_waker(waker);
        match std::pin::Pin::new(&mut *self.reader).poll_read(&mut cx, &mut read_buf) {
            std::task::Poll::Ready(Ok(())) => Ok(read_buf.filled().len()),
            std::task::Poll::Ready(Err(e)) => Err(e),
            std::task::Poll::Pending => Ok(0),
        }
    }

    fn restart_rx(&mut self) {}

    async fn read_until_deadline(
        &mut self,
        buf: &mut [u8],
        deadline_us: u64,
    ) -> Option<Result<usize, Self::Error>> {
        let now_us = self.cmd.now_companion_us();
        if now_us >= deadline_us {
            return None;
        }
        let rem = Duration::from_micros(deadline_us - now_us);
        let sleep = tokio::time::sleep(rem);
        tokio::pin!(sleep);
        tokio::select! {
            biased;
            () = &mut sleep => None,
            res = self.reader.read(buf) => Some(res),
        }
    }
}

async fn write_frame_bounded<W: AsyncWrite + Unpin>(
    writer: &mut W,
    frame: &[u8],
) -> std::io::Result<()> {
    let timeout = Duration::from_micros(DXL_U2D2_TX_TIMEOUT_US);
    tokio::time::timeout(timeout, async {
        writer.write_all(frame).await?;
        writer.flush().await
    })
    .await
    .map_err(|_| std::io::Error::new(std::io::ErrorKind::TimedOut, "U2D2 TX write timeout"))?
}

/// Running `bbnav trunk --dxl-serial` single-process `100 Hz` `U2D2` `JointBus` task handle.
pub struct TrunkDxlU2d2Task {
    shutdown_tx: watch::Sender<bool>,
    task: JoinHandle<Result<(), U2d2Error>>,
    latency_timer_ms: u8,
}

impl TrunkDxlU2d2Task {
    /// Returns the verified Linux FTDI `latency_timer` in milliseconds (`1`).
    #[inline]
    #[must_use]
    pub const fn latency_timer_ms(&self) -> u8 {
        self.latency_timer_ms
    }

    /// Signals graceful shutdown (`SIGINT`/`SIGTERM`), allowing any active posture to complete its
    /// `700 ms` `P1_CROUCH_SAFE` cosine descent and requiring confirmed transmission and flush of
    /// `Torque Enable = 0` within the bounded shutdown window ([`DXL_U2D2_SHUTDOWN_TIMEOUT_US`]).
    ///
    /// Returns `Err` if final `Torque Enable = 0` transmission fails after bounded retries, if
    /// shutdown times out, or if the bus task panics.
    pub async fn stop_graceful(self) -> Result<(), U2d2Error> {
        let _ = self.shutdown_tx.send(true);
        let mut task = self.task;
        match tokio::time::timeout(
            Duration::from_micros(DXL_U2D2_SHUTDOWN_TIMEOUT_US),
            &mut task,
        )
        .await
        {
            Ok(Ok(res)) => res,
            Ok(Err(_join_err)) => Err(U2d2Error::TaskPanicked),
            Err(_elapsed) => {
                task.abort();
                let _ = task.await;
                Err(U2d2Error::ShutdownTimeout)
            }
        }
    }
}

/// Spawns the `100 Hz` single-process `U2D2` `Biped` `JointBus` runner over any generic
/// `AsyncRead + AsyncWrite` stream (used in production after [`open_u2d2_serial`] and in host
/// integration tests over `tokio::io::duplex`).
#[must_use]
pub fn spawn_u2d2_jointbus_io<R, W>(
    reader: R,
    writer: W,
    handle: &CompanionTrunkHandle,
    latency_timer_ms: u8,
    supervisor_cfg: LeggedSupervisorConfig,
) -> TrunkDxlU2d2Task
where
    R: AsyncRead + Unpin + Send + 'static,
    W: AsyncWrite + Unpin + Send + 'static,
{
    let cmd = handle.command_handle();
    let (shutdown_tx, mut shutdown_rx) = watch::channel(false);
    let task = tokio::spawn(async move {
        run_u2d2_bus_loop(
            reader,
            writer,
            cmd,
            latency_timer_ms,
            supervisor_cfg,
            &mut shutdown_rx,
        )
        .await
    });
    TrunkDxlU2d2Task {
        shutdown_tx,
        task,
        latency_timer_ms,
    }
}

/// Validates Linux FTDI `latency_timer = 1 ms`, opens `--dxl-serial` at `2 Mbps` `8N1` exclusive,
/// and spawns the single-process `100 Hz` `Biped` `U2D2` `JointBus` runner.
pub fn start_trunk_dxl_u2d2(
    serial_path: &str,
    handle: &CompanionTrunkHandle,
) -> Result<TrunkDxlU2d2Task, U2d2Error> {
    let (stream, latency_ms) = open_u2d2_serial(serial_path)?;
    let (reader, writer) = tokio::io::split(stream);
    Ok(spawn_u2d2_jointbus_io(
        reader,
        writer,
        handle,
        latency_ms,
        LeggedSupervisorConfig::phonebot_biped_default(),
    ))
}

async fn transmit_torque_mask<W: AsyncWrite + Unpin>(
    writer: &mut W,
    torque_mask: u16,
    tx_buf: &mut [u8; DXL_MAX_FRAME_LEN],
) -> Result<(), String> {
    let mut entries = [(0u8, false); BIPED_SERVO_COUNT];
    for (idx, &id) in BIPED_SERVO_IDS.iter().enumerate() {
        entries[idx] = (id, (torque_mask & (1u16 << idx)) != 0);
    }
    let len = encode_sync_write_torque_enable(&entries, tx_buf)
        .map_err(|e| format!("torque-enable encode error: {e:?}"))?;
    write_frame_bounded(writer, &tx_buf[..len])
        .await
        .map_err(|e| format!("torque-enable write error: {e}"))
}

async fn run_u2d2_bus_loop<R, W>(
    mut reader: R,
    mut writer: W,
    cmd: TrunkCommandHandle,
    latency_timer_ms: u8,
    supervisor_cfg: LeggedSupervisorConfig,
    shutdown_rx: &mut watch::Receiver<bool>,
) -> Result<(), U2d2Error>
where
    R: AsyncRead + Unpin,
    W: AsyncWrite + Unpin,
{
    let mut controller = BipedU2d2Controller::with_config(supervisor_cfg);
    let mut parser = DxlStatusParser::new();
    let mut last_joint_telem = JointBusTelemetry::empty();
    let mut last_servo_vbus = [0u16; MAX_JOINTS];
    let mut tx_buf = [0u8; DXL_MAX_FRAME_LEN];
    let mut confirmed_enabled_mask = 0u16;
    let mut uncertain_energized_mask = 0u16;
    let mut pending_disable_mask = 0u16;
    let mut pending_disable_all = false;
    let mut last_disable_err: Option<String> = None;
    let mut shutdown_started_at: Option<Instant> = None;
    let mut ticker =
        tokio::time::interval_at(Instant::now(), Duration::from_micros(DXL_U2D2_PERIOD_US));
    ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            biased;
            res = shutdown_rx.changed(), if !controller.shutdown_requested() => {
                if res.is_err() || *shutdown_rx.borrow_and_update() {
                    controller.request_shutdown();
                    shutdown_started_at.get_or_insert_with(Instant::now);
                }
            }
            _ = ticker.tick() => {}
        }
        if *shutdown_rx.borrow() {
            controller.request_shutdown();
            shutdown_started_at.get_or_insert_with(Instant::now);
        }

        let (now_us, obs, staged) = cmd.observe_state_and_staged();

        let step = controller.step(now_us, &obs, staged, &last_joint_telem, false);
        let bus_cmd = step.supervisor_out.command;
        let energized = bus_cmd.mode == JointOutputMode::ImpedanceControl;
        let mut pos_arr = [0.0f32; BIPED_SERVO_COUNT];
        for (i, slot) in pos_arr.iter_mut().enumerate() {
            *slot = bus_cmd.targets[i].pos_rad;
        }
        let plan = plan_xl430_writes(&BIPED_SERVO_IDS, energized, bus_cmd.active_mask, &pos_arr);
        let validated_on = plan.torque_mask;

        // Preserve every dropped disable bit (including axes rejected by the XL430 planner or
        // unconfirmed mixed torque writes) until a torque frame confirms those axes are off.
        let dropped_bits = (confirmed_enabled_mask | uncertain_energized_mask) & !validated_on;
        pending_disable_mask |= dropped_bits;
        let desired_on = if pending_disable_all {
            0
        } else {
            validated_on & !pending_disable_mask
        };

        // Safe wire ordering & error gating:
        // - Full disable (`desired_on == 0`): transmit all-13 `Torque Enable = 0` and preserve
        //   `pending_disable_all` on any failure.
        // - Active enable/motion (`desired_on != 0`): gate any new axis enable on confirmed
        //   `Goal Position` write/flush; if Goal Position fails while `pending_disable_mask != 0`,
        //   still transmit a torque frame keeping ONLY already-confirmed still-desired axes ON
        //   and disabling every dropped/unconfirmed axis without enabling any new axis.
        if desired_on == 0 {
            match transmit_torque_mask(&mut writer, 0, &mut tx_buf).await {
                Ok(()) => {
                    confirmed_enabled_mask = 0;
                    uncertain_energized_mask = 0;
                    pending_disable_mask = 0;
                    pending_disable_all = false;
                    last_disable_err = None;
                }
                Err(err) => {
                    confirmed_enabled_mask = 0;
                    pending_disable_all = true;
                    pending_disable_mask |= uncertain_energized_mask;
                    last_disable_err = Some(err);
                }
            }
        } else {
            let active_plan = if desired_on == plan.torque_mask {
                plan
            } else {
                plan_xl430_writes(&BIPED_SERVO_IDS, true, desired_on, &pos_arr)
            };
            let goal_ok = if active_plan.goal_count > 0 {
                match encode_sync_write_goal_position(
                    &active_plan.goal_entries[..active_plan.goal_count],
                    &mut tx_buf,
                ) {
                    Ok(len) => write_frame_bounded(&mut writer, &tx_buf[..len])
                        .await
                        .is_ok(),
                    Err(_) => false,
                }
            } else {
                false
            };
            if goal_ok {
                match transmit_torque_mask(&mut writer, active_plan.torque_mask, &mut tx_buf).await
                {
                    Ok(()) => {
                        confirmed_enabled_mask = active_plan.torque_mask;
                        uncertain_energized_mask = active_plan.torque_mask;
                        pending_disable_mask = 0;
                        last_disable_err = None;
                    }
                    Err(err) => {
                        // Mixed torque write outcome is uncertain: union into uncertain_energized
                        // for shutdown disable retries, keep only previously confirmed & still-
                        // desired axes crouch-eligible, and preserve all requested disable bits.
                        uncertain_energized_mask |= active_plan.torque_mask;
                        confirmed_enabled_mask &= active_plan.torque_mask;
                        pending_disable_mask |= (confirmed_enabled_mask | uncertain_energized_mask)
                            & !active_plan.torque_mask;
                        last_disable_err = Some(err);
                    }
                }
            } else {
                let safe_keep_mask = confirmed_enabled_mask & active_plan.torque_mask;
                if pending_disable_mask != 0 {
                    match transmit_torque_mask(&mut writer, safe_keep_mask, &mut tx_buf).await {
                        Ok(()) => {
                            confirmed_enabled_mask = safe_keep_mask;
                            uncertain_energized_mask = safe_keep_mask;
                            pending_disable_mask = 0;
                            last_disable_err = None;
                        }
                        Err(err) => {
                            confirmed_enabled_mask = safe_keep_mask;
                            last_disable_err = Some(err);
                        }
                    }
                } else {
                    confirmed_enabled_mask = safe_keep_mask;
                }
            }
        }
        controller.record_bus_confirmed_enabled_mask(confirmed_enabled_mask);

        if controller.shutdown_requested() && controller.is_shutdown_settled() {
            let needs_disable =
                pending_disable_all || pending_disable_mask != 0 || uncertain_energized_mask != 0;
            let mut disable_attempts: u8 = u8::from(needs_disable);
            if needs_disable {
                let deadline = shutdown_started_at.unwrap_or_else(Instant::now)
                    + Duration::from_micros(DXL_U2D2_SHUTDOWN_TIMEOUT_US);
                while (pending_disable_all
                    || pending_disable_mask != 0
                    || uncertain_energized_mask != 0)
                    && disable_attempts < DXL_U2D2_SHUTDOWN_DISABLE_MAX_RETRIES
                    && Instant::now() < deadline
                {
                    disable_attempts = disable_attempts.saturating_add(1);
                    match transmit_torque_mask(&mut writer, 0, &mut tx_buf).await {
                        Ok(()) => {
                            uncertain_energized_mask = 0;
                            pending_disable_mask = 0;
                            pending_disable_all = false;
                            last_disable_err = None;
                            break;
                        }
                        Err(err) => {
                            pending_disable_all = true;
                            last_disable_err = Some(err);
                            if disable_attempts < DXL_U2D2_SHUTDOWN_DISABLE_MAX_RETRIES
                                && Instant::now() < deadline
                            {
                                tokio::time::sleep(Duration::from_millis(5)).await;
                            }
                        }
                    }
                }
            }
            publish_u2d2_tap(
                &cmd,
                &last_joint_telem,
                last_servo_vbus,
                step.supervisor_out.phase,
                latency_timer_ms,
            );
            if pending_disable_all || pending_disable_mask != 0 || uncertain_energized_mask != 0 {
                return Err(U2d2Error::ShutdownDisableFailed {
                    attempts: disable_attempts.max(1),
                    last_error: last_disable_err
                        .unwrap_or_else(|| "torque disable write failed".to_string()),
                });
            }
            return Ok(());
        }

        // Single-transaction 19 B Sync Read (Addr 128..=146): vel, pos, vbus, temp.
        {
            let mut rx_source = TokioDxlRxSource {
                reader: &mut reader,
                cmd: &cmd,
            };
            drain_stale_rx(&mut rx_source, &mut parser, 16);
        }
        let sample_start_us = cmd.now_companion_us();
        let sync_read_sent = match encode_sync_read_present_telemetry(&BIPED_SERVO_IDS, &mut tx_buf)
        {
            Ok(len) => write_frame_bounded(&mut writer, &tx_buf[..len])
                .await
                .is_ok(),
            Err(_) => false,
        };

        let read_res = if sync_read_sent {
            let deadline_us = sample_start_us.saturating_add(DXL_U2D2_RX_DEADLINE_US);
            let mut rx_source = TokioDxlRxSource {
                reader: &mut reader,
                cmd: &cmd,
            };
            collect_xl430_telemetry_sync_read(
                &mut rx_source,
                &mut parser,
                &BIPED_SERVO_IDS,
                deadline_us,
            )
            .await
        } else {
            let mut empty = Xl430TelemetrySyncReadResult::<BIPED_SERVO_COUNT>::empty();
            empty.fault.fill(bbdxl::DXL_FAULT_TIMEOUT_BIT);
            empty
        };

        last_joint_telem = xl430_read_to_joint_bus_telemetry(sample_start_us, &read_res);
        last_servo_vbus = [0u16; MAX_JOINTS];
        last_servo_vbus[..BIPED_SERVO_COUNT]
            .copy_from_slice(&read_res.vbus_mv[..BIPED_SERVO_COUNT]);
        let rx_done_us = cmd.now_companion_us().max(sample_start_us);
        if let Some(wire_jt) = joint_bus_to_wire_telemetry(&last_joint_telem) {
            cmd.update_local_joint_telemetry(wire_jt, rx_done_us);
        }
        publish_u2d2_tap(
            &cmd,
            &last_joint_telem,
            last_servo_vbus,
            step.supervisor_out.phase,
            latency_timer_ms,
        );
    }
}

#[inline]
fn finite_opt(v: f32) -> Option<f32> {
    v.is_finite().then_some(v)
}

fn publish_u2d2_tap(
    cmd: &TrunkCommandHandle,
    telem: &JointBusTelemetry,
    servo_vbus_mv: [u16; MAX_JOINTS],
    phase: LeggedPosturePhase,
    latency_timer_ms: u8,
) {
    cmd.publish_joint_telemetry(|tick_us, offset| JointTelemetryTap {
        tick_companion_us: tick_us,
        clock_offset_us: offset,
        uptime_us: telem.uptime_us,
        clock_domain: JointClockDomain::Companion,
        active_mask: telem.active_mask,
        pos_rad: telem.pos_rad.map(finite_opt),
        vel_rad_s: telem.vel_rad_s.map(finite_opt),
        trq_nm: telem.trq_nm.map(finite_opt),
        vbus_mv: telem.vbus_mv,
        servo_vbus_mv: Some(servo_vbus_mv),
        temp_c: telem.temp_c,
        fault: telem.fault,
        supervisor_phase: Some(supervisor_phase_label(phase).to_string()),
        latency_timer_ms: Some(latency_timer_ms),
    });
}
