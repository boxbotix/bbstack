// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Deterministic lockstep loopback-only UDP stepper bridge (`BBMJ` / `BBMR`) for external
//! `MuJoCo` / `MJX` multibody runners.
//!
//! Packed little-endian wire layouts (zero padding; Castagnoli `CRC-32C` via workspace
//! `crc::CRC_32_ISCSI`):
//! - [`StepRequest`] (`357 B`, `CRC-32C` over `0..353`):
//!   `0..4` magic `b"BBMJ"`, `4` version (`1`), `5` `actuator_model` (`0=XL430, 1=moteus`),
//!   `6` `mode` (`0=TorqueOff, 1=ImpedanceControl`), `7..15` `step_seq: u64`,
//!   `15..23` `now_us: u64`, `23..31` `dt_us: u64`, `31..33` `active_mask: u16`,
//!   `33..97` `pos_rad: [f32; 16]`, `97..161` `vel_rad_s: [f32; 16]`,
//!   `161..225` `tau_ff_nm: [f32; 16]`, `225..289` `kp_scale: [f32; 16]`,
//!   `289..353` `kd_scale: [f32; 16]`, `353..357` `crc32c: u32`.
//! - [`StepResponse`] (`300 B`, `CRC-32C` over `0..296`):
//!   `0..4` magic `b"BBMR"`, `4` version (`1`), `5` `imu_read_ok: u8` (`0|1`),
//!   `6..8` `active_mask: u16`, `8..16` `step_seq: u64`, `16..24` `sim_time_us: u64`,
//!   `24..40` `quat_wxyz: [f32; 4]` (FRD), `40..52` `body_rates_rad_s: [f32; 3]` (FRD `rad/s`),
//!   `52..64` `accel_body_m_s2: [f32; 3]` (FRD proper `m/s²`), `64..68` `imu_temp_c: f32` (`°C`),
//!   `68..132` `pos_rad: [f32; 16]` (`rad`), `132..196` `vel_rad_s: [f32; 16]` (`rad/s`),
//!   `196..260` `trq_nm: [f32; 16]` (`N·m`), `260..264` `vbus_mv: [u16; 2]` (`mV`),
//!   `264..280` `temp_c: [i8; 16]` (`°C`), `280..296` `fault: [u8; 16]`,
//!   `296..300` `crc32c: u32`.

use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::time::{Duration, Instant};

use bbcore::{JointAxisTarget, JointBus, JointBusCommand, JointBusTelemetry, JointOutputMode};
use bbwire::{JOINT_POS_MAX_RAD, JOINT_TRQ_MAX_NM, JOINT_VEL_MAX_RAD_S, MAX_JOINTS};
use crc::{CRC_32_ISCSI, Crc};

use crate::joint_plant::{
    ActuatorModel, JointPlant, JointPlantError, PlantImuState, is_valid_imu_values,
    sanitize_xl430_command,
};

pub const STEP_REQUEST_MAGIC: [u8; 4] = *b"BBMJ";
pub const STEP_RESPONSE_MAGIC: [u8; 4] = *b"BBMR";
pub const MUJOCO_UDP_PROTOCOL_VERSION: u8 = 1;
pub const STEP_REQUEST_LEN: usize = 357;
pub const STEP_RESPONSE_LEN: usize = 300;

const CRC32C: Crc<u32> = Crc::<u32>::new(&CRC_32_ISCSI);

#[inline]
fn write_f32_slice(dst: &mut [u8], offset: usize, src: &[f32]) {
    for (i, &val) in src.iter().enumerate() {
        let pos = offset + i * 4;
        dst[pos..pos + 4].copy_from_slice(&val.to_le_bytes());
    }
}

#[inline]
fn read_f32_array<const N: usize>(src: &[u8], offset: usize) -> [f32; N] {
    let mut out = [0.0f32; N];
    for (i, dst) in out.iter_mut().enumerate() {
        let pos = offset + i * 4;
        *dst = f32::from_le_bytes([src[pos], src[pos + 1], src[pos + 2], src[pos + 3]]);
    }
    out
}

#[inline]
fn mode_to_byte(mode: JointOutputMode) -> u8 {
    match mode {
        JointOutputMode::TorqueOff => 0,
        JointOutputMode::ImpedanceControl => 1,
    }
}

#[inline]
fn mode_from_byte(raw: u8) -> Option<JointOutputMode> {
    match raw {
        0 => Some(JointOutputMode::TorqueOff),
        1 => Some(JointOutputMode::ImpedanceControl),
        _ => None,
    }
}

/// Outbound packed `357`-byte lockstep request sent from [`UdpJointPlant`] to an external runner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepRequest {
    pub actuator_model: ActuatorModel,
    pub mode: JointOutputMode,
    pub step_seq: u64,
    pub now_us: u64,
    pub dt_us: u64,
    pub active_mask: u16,
    pub pos_rad: [f32; MAX_JOINTS],
    pub vel_rad_s: [f32; MAX_JOINTS],
    pub tau_ff_nm: [f32; MAX_JOINTS],
    pub kp_scale: [f32; MAX_JOINTS],
    pub kd_scale: [f32; MAX_JOINTS],
}

impl StepRequest {
    /// Constructs a [`StepRequest`] from a [`JointBusCommand`], enforcing `XL430` wire command
    /// sanitization when `actuator_model == ActuatorModel::Xl430PositionServo` and failing closed
    /// to `TorqueOff` on non-finite `moteus` command inputs.
    #[must_use]
    pub fn from_command(
        actuator_model: ActuatorModel,
        step_seq: u64,
        now_us: u64,
        dt_us: u64,
        cmd: &JointBusCommand,
    ) -> Self {
        let sanitized = match actuator_model {
            ActuatorModel::Xl430PositionServo => sanitize_xl430_command(cmd),
            ActuatorModel::MoteusFocImpedance => sanitize_moteus_command(cmd),
        };
        let mut pos_rad = [0.0f32; MAX_JOINTS];
        let mut vel_rad_s = [0.0f32; MAX_JOINTS];
        let mut tau_ff_nm = [0.0f32; MAX_JOINTS];
        let mut kp_scale = [0.0f32; MAX_JOINTS];
        let mut kd_scale = [0.0f32; MAX_JOINTS];
        if sanitized.mode == JointOutputMode::ImpedanceControl {
            for idx in 0..MAX_JOINTS {
                if (sanitized.active_mask & (1u16 << idx)) != 0 {
                    let t = sanitized.targets[idx];
                    pos_rad[idx] = t.pos_rad;
                    vel_rad_s[idx] = t.vel_rad_s;
                    tau_ff_nm[idx] = t.tau_ff_nm;
                    kp_scale[idx] = t.kp_scale;
                    kd_scale[idx] = t.kd_scale;
                }
            }
        }
        Self {
            actuator_model,
            mode: sanitized.mode,
            step_seq,
            now_us,
            dt_us,
            active_mask: sanitized.active_mask,
            pos_rad,
            vel_rad_s,
            tau_ff_nm,
            kp_scale,
            kd_scale,
        }
    }

    /// Converts this wire request back into a [`JointBusCommand`].
    #[must_use]
    pub fn to_command(&self) -> JointBusCommand {
        if self.mode == JointOutputMode::TorqueOff || self.active_mask == 0 {
            return JointBusCommand::torque_off();
        }
        let mut targets = [JointAxisTarget::ZERO; MAX_JOINTS];
        for (idx, dst) in targets.iter_mut().enumerate() {
            if (self.active_mask & (1u16 << idx)) != 0 {
                *dst = JointAxisTarget {
                    pos_rad: self.pos_rad[idx],
                    vel_rad_s: self.vel_rad_s[idx],
                    tau_ff_nm: self.tau_ff_nm[idx],
                    kp_scale: self.kp_scale[idx],
                    kd_scale: self.kd_scale[idx],
                };
            }
        }
        JointBusCommand {
            mode: self.mode,
            active_mask: self.active_mask,
            targets,
        }
    }

    /// Encodes into the packed `357`-byte little-endian datagram with trailing `CRC-32C`.
    #[must_use]
    pub fn encode(&self) -> [u8; STEP_REQUEST_LEN] {
        let mut buf = [0u8; STEP_REQUEST_LEN];
        buf[0..4].copy_from_slice(&STEP_REQUEST_MAGIC);
        buf[4] = MUJOCO_UDP_PROTOCOL_VERSION;
        buf[5] = self.actuator_model.as_byte();
        buf[6] = mode_to_byte(self.mode);
        buf[7..15].copy_from_slice(&self.step_seq.to_le_bytes());
        buf[15..23].copy_from_slice(&self.now_us.to_le_bytes());
        buf[23..31].copy_from_slice(&self.dt_us.to_le_bytes());
        buf[31..33].copy_from_slice(&self.active_mask.to_le_bytes());
        write_f32_slice(&mut buf, 33, &self.pos_rad);
        write_f32_slice(&mut buf, 97, &self.vel_rad_s);
        write_f32_slice(&mut buf, 161, &self.tau_ff_nm);
        write_f32_slice(&mut buf, 225, &self.kp_scale);
        write_f32_slice(&mut buf, 289, &self.kd_scale);
        let crc = CRC32C.checksum(&buf[..353]);
        buf[353..357].copy_from_slice(&crc.to_le_bytes());
        buf
    }

    /// Decodes and validates a packed `357`-byte [`StepRequest`].
    pub fn decode(bytes: &[u8]) -> Result<Self, JointPlantError> {
        if bytes.len() != STEP_REQUEST_LEN {
            return Err(JointPlantError::InvalidFrame);
        }
        if bytes[0..4] != STEP_REQUEST_MAGIC || bytes[4] != MUJOCO_UDP_PROTOCOL_VERSION {
            return Err(JointPlantError::InvalidFrame);
        }
        let expected_crc = CRC32C.checksum(&bytes[..353]);
        let actual_crc = u32::from_le_bytes([bytes[353], bytes[354], bytes[355], bytes[356]]);
        if actual_crc != expected_crc {
            return Err(JointPlantError::InvalidFrame);
        }
        let actuator_model =
            ActuatorModel::from_byte(bytes[5]).ok_or(JointPlantError::InvalidFrame)?;
        let mode = mode_from_byte(bytes[6]).ok_or(JointPlantError::InvalidFrame)?;
        let step_seq = u64::from_le_bytes(bytes[7..15].try_into().unwrap());
        let now_us = u64::from_le_bytes(bytes[15..23].try_into().unwrap());
        let dt_us = u64::from_le_bytes(bytes[23..31].try_into().unwrap());
        let active_mask = u16::from_le_bytes([bytes[31], bytes[32]]);
        let pos_rad = read_f32_array::<MAX_JOINTS>(bytes, 33);
        let vel_rad_s = read_f32_array::<MAX_JOINTS>(bytes, 97);
        let tau_ff_nm = read_f32_array::<MAX_JOINTS>(bytes, 161);
        let kp_scale = read_f32_array::<MAX_JOINTS>(bytes, 225);
        let kd_scale = read_f32_array::<MAX_JOINTS>(bytes, 289);
        Ok(Self {
            actuator_model,
            mode,
            step_seq,
            now_us,
            dt_us,
            active_mask,
            pos_rad,
            vel_rad_s,
            tau_ff_nm,
            kp_scale,
            kd_scale,
        })
    }
}

fn sanitize_moteus_command(cmd: &JointBusCommand) -> JointBusCommand {
    if cmd.mode == JointOutputMode::TorqueOff || cmd.active_mask == 0 {
        return JointBusCommand::torque_off();
    }
    let mut targets = [JointAxisTarget::ZERO; MAX_JOINTS];
    for (idx, dst) in targets.iter_mut().enumerate() {
        if (cmd.active_mask & (1u16 << idx)) != 0 {
            let t = cmd.targets[idx];
            if !t.pos_rad.is_finite()
                || !t.vel_rad_s.is_finite()
                || !t.tau_ff_nm.is_finite()
                || !t.kp_scale.is_finite()
                || !t.kd_scale.is_finite()
            {
                return JointBusCommand::torque_off();
            }
            *dst = t;
        }
    }
    JointBusCommand {
        mode: JointOutputMode::ImpedanceControl,
        active_mask: cmd.active_mask,
        targets,
    }
}

/// Inbound packed `300`-byte lockstep response returned by an external `MuJoCo` / `MJX` runner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepResponse {
    pub imu_read_ok: bool,
    pub active_mask: u16,
    pub step_seq: u64,
    pub sim_time_us: u64,
    pub quat_wxyz: [f32; 4],
    pub body_rates_rad_s: [f32; 3],
    pub accel_body_m_s2: [f32; 3],
    pub imu_temp_c: f32,
    pub pos_rad: [f32; MAX_JOINTS],
    pub vel_rad_s: [f32; MAX_JOINTS],
    pub trq_nm: [f32; MAX_JOINTS],
    pub vbus_mv: [u16; 2],
    pub temp_c: [i8; MAX_JOINTS],
    pub fault: [u8; MAX_JOINTS],
}

impl StepResponse {
    /// Builds a [`StepResponse`] from a runner's stepped telemetry and IMU state.
    #[must_use]
    pub fn from_feedback(
        step_seq: u64,
        sim_time_us: u64,
        joints: &JointBusTelemetry,
        imu: &PlantImuState,
    ) -> Self {
        Self {
            imu_read_ok: imu.read_ok,
            active_mask: joints.active_mask,
            step_seq,
            sim_time_us,
            quat_wxyz: imu.quat_wxyz,
            body_rates_rad_s: imu.body_rates_rad_s,
            accel_body_m_s2: imu.accel_body_m_s2,
            imu_temp_c: imu.temp_c,
            pos_rad: joints.pos_rad,
            vel_rad_s: joints.vel_rad_s,
            trq_nm: joints.trq_nm,
            vbus_mv: joints.vbus_mv,
            temp_c: joints.temp_c,
            fault: joints.fault,
        }
    }

    /// Encodes into the packed `300`-byte little-endian datagram with trailing `CRC-32C`.
    #[must_use]
    pub fn encode(&self) -> [u8; STEP_RESPONSE_LEN] {
        let mut buf = [0u8; STEP_RESPONSE_LEN];
        buf[0..4].copy_from_slice(&STEP_RESPONSE_MAGIC);
        buf[4] = MUJOCO_UDP_PROTOCOL_VERSION;
        buf[5] = u8::from(self.imu_read_ok);
        buf[6..8].copy_from_slice(&self.active_mask.to_le_bytes());
        buf[8..16].copy_from_slice(&self.step_seq.to_le_bytes());
        buf[16..24].copy_from_slice(&self.sim_time_us.to_le_bytes());
        write_f32_slice(&mut buf, 24, &self.quat_wxyz);
        write_f32_slice(&mut buf, 40, &self.body_rates_rad_s);
        write_f32_slice(&mut buf, 52, &self.accel_body_m_s2);
        buf[64..68].copy_from_slice(&self.imu_temp_c.to_le_bytes());
        write_f32_slice(&mut buf, 68, &self.pos_rad);
        write_f32_slice(&mut buf, 132, &self.vel_rad_s);
        write_f32_slice(&mut buf, 196, &self.trq_nm);
        buf[260..262].copy_from_slice(&self.vbus_mv[0].to_le_bytes());
        buf[262..264].copy_from_slice(&self.vbus_mv[1].to_le_bytes());
        for (i, &t) in self.temp_c.iter().enumerate() {
            buf[264 + i] = t as u8;
        }
        buf[280..296].copy_from_slice(&self.fault);
        let crc = CRC32C.checksum(&buf[..296]);
        buf[296..300].copy_from_slice(&crc.to_le_bytes());
        buf
    }

    /// Decodes and strictly validates a packed `300`-byte [`StepResponse`].
    pub fn decode(bytes: &[u8]) -> Result<Self, JointPlantError> {
        if bytes.len() != STEP_RESPONSE_LEN {
            return Err(JointPlantError::InvalidFrame);
        }
        if bytes[0..4] != STEP_RESPONSE_MAGIC || bytes[4] != MUJOCO_UDP_PROTOCOL_VERSION {
            return Err(JointPlantError::InvalidFrame);
        }
        let expected_crc = CRC32C.checksum(&bytes[..296]);
        let actual_crc = u32::from_le_bytes([bytes[296], bytes[297], bytes[298], bytes[299]]);
        if actual_crc != expected_crc {
            return Err(JointPlantError::InvalidFrame);
        }
        let imu_read_ok = match bytes[5] {
            0 => false,
            1 => true,
            _ => return Err(JointPlantError::InvalidFrame),
        };
        let active_mask = u16::from_le_bytes([bytes[6], bytes[7]]);
        let step_seq = u64::from_le_bytes(bytes[8..16].try_into().unwrap());
        let sim_time_us = u64::from_le_bytes(bytes[16..24].try_into().unwrap());
        let quat_wxyz = read_f32_array::<4>(bytes, 24);
        let body_rates_rad_s = read_f32_array::<3>(bytes, 40);
        let accel_body_m_s2 = read_f32_array::<3>(bytes, 52);
        let imu_temp_c = f32::from_le_bytes([bytes[64], bytes[65], bytes[66], bytes[67]]);
        if imu_read_ok
            && !is_valid_imu_values(quat_wxyz, body_rates_rad_s, accel_body_m_s2, imu_temp_c)
        {
            return Err(JointPlantError::InvalidFeedback);
        }

        let pos_rad = read_f32_array::<MAX_JOINTS>(bytes, 68);
        let vel_rad_s = read_f32_array::<MAX_JOINTS>(bytes, 132);
        let trq_nm = read_f32_array::<MAX_JOINTS>(bytes, 196);
        for idx in 0..MAX_JOINTS {
            if (active_mask & (1u16 << idx)) != 0 {
                let p = pos_rad[idx];
                let v = vel_rad_s[idx];
                let t = trq_nm[idx];
                if !p.is_finite()
                    || p.abs() > JOINT_POS_MAX_RAD
                    || !v.is_finite()
                    || v.abs() > JOINT_VEL_MAX_RAD_S
                    || !t.is_finite()
                    || t.abs() > JOINT_TRQ_MAX_NM
                {
                    return Err(JointPlantError::InvalidFeedback);
                }
            }
        }

        let vbus_mv = [
            u16::from_le_bytes([bytes[260], bytes[261]]),
            u16::from_le_bytes([bytes[262], bytes[263]]),
        ];
        let mut temp_c = [0i8; MAX_JOINTS];
        for (i, dst) in temp_c.iter_mut().enumerate() {
            *dst = bytes[264 + i] as i8;
        }
        let mut fault = [0u8; MAX_JOINTS];
        fault.copy_from_slice(&bytes[280..296]);

        Ok(Self {
            imu_read_ok,
            active_mask,
            step_seq,
            sim_time_us,
            quat_wxyz,
            body_rates_rad_s,
            accel_body_m_s2,
            imu_temp_c,
            pos_rad,
            vel_rad_s,
            trq_nm,
            vbus_mv,
            temp_c,
            fault,
        })
    }
}

/// Deterministic lockstep loopback-only UDP [`JointPlant`] talking to an external `MuJoCo`/`MJX`
/// runner over fixed-size packed binary datagrams (`357 B` request / `300 B` response).
#[derive(Debug)]
pub struct UdpJointPlant {
    socket: UdpSocket,
    peer_addr: SocketAddr,
    actuator_model: ActuatorModel,
    step_timeout: Duration,
    staged_cmd: JointBusCommand,
    last_telemetry: JointBusTelemetry,
    step_seq: u64,
    confirmed_sim_time_us: u64,
}

impl UdpJointPlant {
    /// Creates a lockstep loopback-only UDP plant bound to `bind_addr` communicating exclusively
    /// with `peer_addr`. Rejects any non-loopback address (`#41`) or zero `step_timeout`.
    pub fn new(
        bind_addr: SocketAddr,
        peer_addr: SocketAddr,
        actuator_model: ActuatorModel,
        step_timeout: Duration,
        initial_telemetry: JointBusTelemetry,
    ) -> Result<Self, JointPlantError> {
        if !bind_addr.ip().is_loopback() || !peer_addr.ip().is_loopback() {
            return Err(JointPlantError::NonLoopbackAddress);
        }
        if step_timeout.is_zero() || Instant::now().checked_add(step_timeout).is_none() {
            return Err(JointPlantError::InvalidFeedback);
        }
        let socket =
            UdpSocket::bind(bind_addr).map_err(|e| JointPlantError::Transport(e.to_string()))?;
        socket
            .set_write_timeout(Some(step_timeout))
            .map_err(|_| JointPlantError::InvalidFeedback)?;
        socket
            .set_read_timeout(Some(step_timeout))
            .map_err(|_| JointPlantError::InvalidFeedback)?;
        Ok(Self {
            socket,
            peer_addr,
            actuator_model,
            step_timeout,
            staged_cmd: JointBusCommand::torque_off(),
            last_telemetry: initial_telemetry,
            step_seq: 0,
            confirmed_sim_time_us: 0,
        })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.socket.local_addr()
    }

    #[inline]
    #[must_use]
    pub const fn peer_addr(&self) -> SocketAddr {
        self.peer_addr
    }

    #[inline]
    #[must_use]
    pub const fn actuator_model(&self) -> ActuatorModel {
        self.actuator_model
    }

    #[inline]
    #[must_use]
    pub const fn step_seq(&self) -> u64 {
        self.step_seq
    }

    #[inline]
    #[must_use]
    pub const fn confirmed_sim_time_us(&self) -> u64 {
        self.confirmed_sim_time_us
    }
}

impl JointBus for UdpJointPlant {
    type Error = JointPlantError;

    fn write_command(&mut self, cmd: &JointBusCommand) -> Result<(), Self::Error> {
        self.staged_cmd = *cmd;
        Ok(())
    }

    fn read_telemetry(&mut self) -> Result<JointBusTelemetry, Self::Error> {
        Ok(self.last_telemetry)
    }
}

impl JointPlant for UdpJointPlant {
    fn step_plant(&mut self, now_us: u64, dt_us: u64) -> Result<PlantImuState, JointPlantError> {
        let deadline = Instant::now()
            .checked_add(self.step_timeout)
            .ok_or(JointPlantError::InvalidFeedback)?;
        let expected_sim_time_us = self
            .confirmed_sim_time_us
            .checked_add(dt_us)
            .ok_or(JointPlantError::InvalidFeedback)?;
        let seq = self
            .step_seq
            .checked_add(1)
            .ok_or(JointPlantError::InvalidFeedback)?;
        self.step_seq = seq;

        let req =
            StepRequest::from_command(self.actuator_model, seq, now_us, dt_us, &self.staged_cmd);
        let wire_req = req.encode();

        let Some(send_remaining) = deadline.checked_duration_since(Instant::now()) else {
            return Err(JointPlantError::Timeout);
        };
        if send_remaining.is_zero() {
            return Err(JointPlantError::Timeout);
        }
        self.socket
            .set_write_timeout(Some(send_remaining))
            .map_err(|e| JointPlantError::Transport(e.to_string()))?;
        match self.socket.send_to(&wire_req, self.peer_addr) {
            Ok(n) if n == wire_req.len() => {}
            Ok(_) => {
                return Err(JointPlantError::Transport(
                    "short UDP step request send".to_string(),
                ));
            }
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                ) =>
            {
                return Err(JointPlantError::Timeout);
            }
            Err(e) => return Err(JointPlantError::Transport(e.to_string())),
        }

        let mut rx_buf = [0u8; STEP_RESPONSE_LEN + 16];
        loop {
            let Some(remaining) = deadline.checked_duration_since(Instant::now()) else {
                return Err(JointPlantError::Timeout);
            };
            if remaining.is_zero() {
                return Err(JointPlantError::Timeout);
            }
            self.socket
                .set_read_timeout(Some(remaining))
                .map_err(|e| JointPlantError::Transport(e.to_string()))?;

            let (n, src) = match self.socket.recv_from(&mut rx_buf) {
                Ok(pair) => pair,
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
                    ) =>
                {
                    return Err(JointPlantError::Timeout);
                }
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(JointPlantError::Transport(e.to_string())),
            };

            if Instant::now() > deadline {
                return Err(JointPlantError::Timeout);
            }

            if src != self.peer_addr {
                return Err(JointPlantError::InvalidFrame);
            }

            let resp = StepResponse::decode(&rx_buf[..n])?;
            if resp.step_seq < seq {
                // Drain stale reply from an earlier timed-out step within the remaining deadline.
                continue;
            }
            if resp.step_seq > seq {
                return Err(JointPlantError::SequenceMismatch {
                    expected: seq,
                    got: resp.step_seq,
                });
            }
            if resp.sim_time_us != expected_sim_time_us {
                return Err(JointPlantError::SimTimeMismatch {
                    expected_us: expected_sim_time_us,
                    got_us: resp.sim_time_us,
                });
            }

            self.confirmed_sim_time_us = expected_sim_time_us;

            let mut pos_rad = [0.0f32; MAX_JOINTS];
            let mut vel_rad_s = [0.0f32; MAX_JOINTS];
            let mut trq_nm = [0.0f32; MAX_JOINTS];
            for idx in 0..MAX_JOINTS {
                if (resp.active_mask & (1u16 << idx)) != 0 {
                    pos_rad[idx] = resp.pos_rad[idx];
                    vel_rad_s[idx] = resp.vel_rad_s[idx];
                    trq_nm[idx] = match self.actuator_model {
                        ActuatorModel::Xl430PositionServo => 0.0,
                        ActuatorModel::MoteusFocImpedance => resp.trq_nm[idx],
                    };
                }
            }
            self.last_telemetry = JointBusTelemetry {
                uptime_us: now_us,
                active_mask: resp.active_mask,
                pos_rad,
                vel_rad_s,
                trq_nm,
                vbus_mv: resp.vbus_mv,
                temp_c: resp.temp_c,
                fault: resp.fault,
            };

            return Ok(PlantImuState {
                sample_mcu_us: now_us,
                read_ok: resp.imu_read_ok,
                quat_wxyz: resp.quat_wxyz,
                body_rates_rad_s: resp.body_rates_rad_s,
                accel_body_m_s2: resp.accel_body_m_s2,
                temp_c: resp.imu_temp_c,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::joint_plant::{JOINT_BUS_PERIOD_US, JointActuatorFixture, XL430_FIXTURE_VBUS_MV};
    use std::net::{IpAddr, Ipv4Addr};

    /// Independent bitwise Castagnoli `CRC-32C` (`0x82F6_3B78` reflected polynomial) test oracle.
    const fn oracle_crc32c_bitwise(bytes: &[u8]) -> u32 {
        let mut crc: u32 = 0xFFFF_FFFF;
        let mut idx = 0usize;
        while idx < bytes.len() {
            crc ^= bytes[idx] as u32;
            let mut bit = 0;
            while bit < 8 {
                let mask = (crc & 1).wrapping_neg();
                crc = (crc >> 1) ^ (0x82F6_3B78 & mask);
                bit += 1;
            }
            idx += 1;
        }
        !crc
    }

    fn loopback(port: u16) -> SocketAddr {
        SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), port)
    }

    fn sample_response(step_seq: u64, sim_time_us: u64, active_mask: u16) -> StepResponse {
        let mut pos_rad = [0.0f32; MAX_JOINTS];
        let mut vel_rad_s = [0.0f32; MAX_JOINTS];
        let mut trq_nm = [0.0f32; MAX_JOINTS];
        pos_rad[0] = 0.25;
        vel_rad_s[0] = -0.5;
        trq_nm[0] = 4.25;
        StepResponse {
            imu_read_ok: true,
            active_mask,
            step_seq,
            sim_time_us,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            body_rates_rad_s: [0.01, -0.02, 0.03],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            imu_temp_c: 28.5,
            pos_rad,
            vel_rad_s,
            trq_nm,
            vbus_mv: [19_400, 19_300],
            temp_c: [31; MAX_JOINTS],
            fault: [0; MAX_JOINTS],
        }
    }

    // spec: sitl-physics / Packed lockstep loopback-UDP external `MuJoCo` stepper contract and closed-loop `bbpolicy` verification
    #[test]
    fn step_request_and_response_match_independent_byte_offset_and_bitwise_crc32c_oracle() {
        let mut pos = [0.0f32; MAX_JOINTS];
        let mut vel = [0.0f32; MAX_JOINTS];
        let mut tau = [0.0f32; MAX_JOINTS];
        let mut kp = [0.0f32; MAX_JOINTS];
        let mut kd = [0.0f32; MAX_JOINTS];
        pos[0] = 0.5;
        pos[15] = -1.25;
        vel[1] = 2.5;
        tau[2] = -3.75;
        kp[3] = 1.25;
        kd[4] = 0.75;

        let req = StepRequest {
            actuator_model: ActuatorModel::MoteusFocImpedance,
            mode: JointOutputMode::ImpedanceControl,
            step_seq: 0x0102_0304_0506_0708,
            now_us: 1_234_567,
            dt_us: 5_000,
            active_mask: 0x801F,
            pos_rad: pos,
            vel_rad_s: vel,
            tau_ff_nm: tau,
            kp_scale: kp,
            kd_scale: kd,
        };
        let req_bytes = req.encode();
        assert_eq!(req_bytes.len(), 357);
        assert_eq!(&req_bytes[0..4], b"BBMJ");
        assert_eq!(req_bytes[4], 1);
        assert_eq!(req_bytes[5], 1); // MoteusFocImpedance
        assert_eq!(req_bytes[6], 1); // ImpedanceControl
        assert_eq!(&req_bytes[7..15], &0x0102_0304_0506_0708u64.to_le_bytes());
        assert_eq!(&req_bytes[15..23], &1_234_567u64.to_le_bytes());
        assert_eq!(&req_bytes[23..31], &5_000u64.to_le_bytes());
        assert_eq!(&req_bytes[31..33], &0x801Fu16.to_le_bytes());
        assert_eq!(&req_bytes[33..37], &0.5f32.to_le_bytes());
        assert_eq!(&req_bytes[93..97], &(-1.25f32).to_le_bytes());
        assert_eq!(&req_bytes[101..105], &2.5f32.to_le_bytes());
        assert_eq!(&req_bytes[169..173], &(-3.75f32).to_le_bytes());
        assert_eq!(&req_bytes[237..241], &1.25f32.to_le_bytes());
        assert_eq!(&req_bytes[305..309], &0.75f32.to_le_bytes());
        let expected_req_crc = oracle_crc32c_bitwise(&req_bytes[..353]);
        assert_eq!(&req_bytes[353..357], &expected_req_crc.to_le_bytes());
        assert_eq!(StepRequest::decode(&req_bytes), Ok(req));

        // Corrupting a single bit, bad magic (with valid CRC), bad version (with valid CRC),
        // or short length in request fails decode.
        let mut bad_req = req_bytes;
        bad_req[10] ^= 0x01;
        assert_eq!(
            StepRequest::decode(&bad_req),
            Err(JointPlantError::InvalidFrame)
        );
        let mut bad_req_magic = req_bytes;
        bad_req_magic[0] = b'X';
        let c = oracle_crc32c_bitwise(&bad_req_magic[..353]);
        bad_req_magic[353..357].copy_from_slice(&c.to_le_bytes());
        assert_eq!(
            StepRequest::decode(&bad_req_magic),
            Err(JointPlantError::InvalidFrame)
        );
        let mut bad_req_ver = req_bytes;
        bad_req_ver[4] = 2;
        let c = oracle_crc32c_bitwise(&bad_req_ver[..353]);
        bad_req_ver[353..357].copy_from_slice(&c.to_le_bytes());
        assert_eq!(
            StepRequest::decode(&bad_req_ver),
            Err(JointPlantError::InvalidFrame)
        );
        assert_eq!(
            StepRequest::decode(&req_bytes[..356]),
            Err(JointPlantError::InvalidFrame)
        );

        // Moteus command sanitization via StepRequest::from_command: preserves active bit 3,
        // ignores inactive bit 1 NaN, fails closed on TorqueOff, active_mask==0, or any active NaN.
        let mut m_cmd = JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: 1u16 << 3,
            targets: [JointAxisTarget::ZERO; MAX_JOINTS],
        };
        m_cmd.targets[3] = JointAxisTarget {
            pos_rad: 0.4,
            vel_rad_s: -1.2,
            tau_ff_nm: 3.5,
            kp_scale: 1.1,
            kd_scale: 0.9,
        };
        m_cmd.targets[1].pos_rad = f32::NAN;
        let m_req = StepRequest::from_command(ActuatorModel::MoteusFocImpedance, 1, 10, 5, &m_cmd);
        assert_eq!(m_req.mode, JointOutputMode::ImpedanceControl);
        assert_eq!(m_req.active_mask, 1u16 << 3);
        assert_eq!(m_req.pos_rad[3], 0.4);
        assert_eq!(m_req.vel_rad_s[3], -1.2);
        assert_eq!(m_req.tau_ff_nm[3], 3.5);
        assert_eq!(m_req.kp_scale[3], 1.1);
        assert_eq!(m_req.kd_scale[3], 0.9);
        assert_eq!(m_req.pos_rad[1], 0.0);

        let mut m_off = m_cmd;
        m_off.mode = JointOutputMode::TorqueOff;
        assert_eq!(
            StepRequest::from_command(ActuatorModel::MoteusFocImpedance, 1, 10, 5, &m_off).mode,
            JointOutputMode::TorqueOff
        );
        let mut m_empty = m_cmd;
        m_empty.active_mask = 0;
        assert_eq!(
            StepRequest::from_command(ActuatorModel::MoteusFocImpedance, 1, 10, 5, &m_empty).mode,
            JointOutputMode::TorqueOff
        );
        for field_idx in 0..5 {
            let mut bad = m_cmd;
            match field_idx {
                0 => bad.targets[3].pos_rad = f32::NAN,
                1 => bad.targets[3].vel_rad_s = f32::NAN,
                2 => bad.targets[3].tau_ff_nm = f32::NAN,
                3 => bad.targets[3].kp_scale = f32::NAN,
                _ => bad.targets[3].kd_scale = f32::NAN,
            }
            assert_eq!(
                StepRequest::from_command(ActuatorModel::MoteusFocImpedance, 1, 10, 5, &bad).mode,
                JointOutputMode::TorqueOff
            );
        }

        let resp = sample_response(42, 210_000, 0x0001);
        let resp_bytes = resp.encode();
        assert_eq!(resp_bytes.len(), 300);
        assert_eq!(&resp_bytes[0..4], b"BBMR");
        assert_eq!(resp_bytes[4], 1);
        assert_eq!(resp_bytes[5], 1);
        assert_eq!(&resp_bytes[6..8], &0x0001u16.to_le_bytes());
        assert_eq!(&resp_bytes[8..16], &42u64.to_le_bytes());
        assert_eq!(&resp_bytes[16..24], &210_000u64.to_le_bytes());
        assert_eq!(&resp_bytes[24..28], &1.0f32.to_le_bytes());
        assert_eq!(&resp_bytes[40..44], &0.01f32.to_le_bytes());
        assert_eq!(&resp_bytes[60..64], &(-9.806_65f32).to_le_bytes());
        assert_eq!(&resp_bytes[64..68], &28.5f32.to_le_bytes());
        assert_eq!(&resp_bytes[68..72], &0.25f32.to_le_bytes());
        assert_eq!(&resp_bytes[132..136], &(-0.5f32).to_le_bytes());
        assert_eq!(&resp_bytes[196..200], &4.25f32.to_le_bytes());
        assert_eq!(&resp_bytes[260..262], &19_400u16.to_le_bytes());
        assert_eq!(&resp_bytes[262..264], &19_300u16.to_le_bytes());
        assert_eq!(resp_bytes[264], 31u8);
        assert_eq!(resp_bytes[280], 0u8);
        let expected_resp_crc = oracle_crc32c_bitwise(&resp_bytes[..296]);
        assert_eq!(&resp_bytes[296..300], &expected_resp_crc.to_le_bytes());
        assert_eq!(StepResponse::decode(&resp_bytes), Ok(resp));

        // Bad response magic (valid version + CRC) and bad version (valid magic + CRC).
        let mut bad_resp_magic = resp_bytes;
        bad_resp_magic[0] = b'X';
        let c = oracle_crc32c_bitwise(&bad_resp_magic[..296]);
        bad_resp_magic[296..300].copy_from_slice(&c.to_le_bytes());
        assert_eq!(
            StepResponse::decode(&bad_resp_magic),
            Err(JointPlantError::InvalidFrame)
        );
        let mut bad_resp_ver = resp_bytes;
        bad_resp_ver[4] = 9;
        let c = oracle_crc32c_bitwise(&bad_resp_ver[..296]);
        bad_resp_ver[296..300].copy_from_slice(&c.to_le_bytes());
        assert_eq!(
            StepResponse::decode(&bad_resp_ver),
            Err(JointPlantError::InvalidFrame)
        );

        // imu_read_ok == false (0) decodes cleanly even with zeroed quaternion.
        let mut imu_off = resp;
        imu_off.imu_read_ok = false;
        imu_off.quat_wxyz = [0.0; 4];
        assert_eq!(StepResponse::decode(&imu_off.encode()), Ok(imu_off));

        // Exact inclusive wire bounds on active bit 3 pass (with inactive bit 1 NaN ignored);
        // any single over-bound or NaN on active bit 3 fails closed.
        let mut boundary_resp = sample_response(42, 210_000, 1u16 << 3);
        boundary_resp.pos_rad[3] = JOINT_POS_MAX_RAD;
        boundary_resp.vel_rad_s[3] = -JOINT_VEL_MAX_RAD_S;
        boundary_resp.trq_nm[3] = JOINT_TRQ_MAX_NM;
        boundary_resp.pos_rad[1] = f32::NAN;
        assert!(StepResponse::decode(&boundary_resp.encode()).is_ok());

        for case in 0..6 {
            let mut bad = boundary_resp;
            bad.pos_rad[1] = 0.0;
            match case {
                0 => bad.pos_rad[3] = JOINT_POS_MAX_RAD + 0.01,
                1 => bad.pos_rad[3] = f32::NAN,
                2 => bad.vel_rad_s[3] = JOINT_VEL_MAX_RAD_S + 0.01,
                3 => bad.vel_rad_s[3] = f32::NAN,
                4 => bad.trq_nm[3] = JOINT_TRQ_MAX_NM + 0.01,
                _ => bad.trq_nm[3] = f32::NAN,
            }
            assert_eq!(
                StepResponse::decode(&bad.encode()),
                Err(JointPlantError::InvalidFeedback)
            );
        }

        // Bad imu_read_ok enum (2) and degenerate quat when imu_read_ok==1 fail closed.
        let mut bad_enum = resp_bytes;
        bad_enum[5] = 2;
        let bad_crc = oracle_crc32c_bitwise(&bad_enum[..296]);
        bad_enum[296..300].copy_from_slice(&bad_crc.to_le_bytes());
        assert_eq!(
            StepResponse::decode(&bad_enum),
            Err(JointPlantError::InvalidFrame)
        );

        let mut degen_quat = resp;
        degen_quat.quat_wxyz = [0.0; 4];
        assert_eq!(
            StepResponse::decode(&degen_quat.encode()),
            Err(JointPlantError::InvalidFeedback)
        );
    }

    // spec: sitl-physics / Packed lockstep loopback-UDP external `MuJoCo` stepper contract and closed-loop `bbpolicy` verification
    #[test]
    fn udp_joint_plant_rejects_non_loopback_wrong_sim_time_wrong_peer_future_seq_and_timeout() {
        let non_loopback = SocketAddr::new(IpAddr::V4(Ipv4Addr::new(192, 168, 1, 50)), 9100);
        assert_eq!(
            UdpJointPlant::new(
                non_loopback,
                loopback(9100),
                ActuatorModel::Xl430PositionServo,
                Duration::from_millis(50),
                JointBusTelemetry::empty(),
            )
            .unwrap_err(),
            JointPlantError::NonLoopbackAddress
        );
        assert_eq!(
            UdpJointPlant::new(
                loopback(0),
                non_loopback,
                ActuatorModel::Xl430PositionServo,
                Duration::from_millis(50),
                JointBusTelemetry::empty(),
            )
            .unwrap_err(),
            JointPlantError::NonLoopbackAddress
        );

        let peer = UdpSocket::bind(loopback(0)).unwrap();
        let peer_addr = peer.local_addr().unwrap();
        let rogue = UdpSocket::bind(loopback(0)).unwrap();
        peer.set_read_timeout(Some(Duration::from_millis(200)))
            .unwrap();

        let mut plant = UdpJointPlant::new(
            loopback(0),
            peer_addr,
            ActuatorModel::Xl430PositionServo,
            Duration::from_millis(40),
            JointBusTelemetry::empty(),
        )
        .unwrap();
        let plant_addr = plant.local_addr().unwrap();

        // 1. Timeout when peer stays silent.
        assert_eq!(
            plant.step_plant(5_000, JOINT_BUS_PERIOD_US),
            Err(JointPlantError::Timeout)
        );
        let mut req_buf = [0u8; STEP_REQUEST_LEN];
        let (n, _) = peer.recv_from(&mut req_buf).unwrap();
        assert_eq!(StepRequest::decode(&req_buf[..n]).unwrap().step_seq, 1);

        // 2. Wrong-peer packet rejected immediately.
        let rogue_resp = sample_response(2, 5_000, 0x0001).encode();
        rogue.send_to(&rogue_resp, plant_addr).unwrap();
        assert_eq!(
            plant.step_plant(10_000, JOINT_BUS_PERIOD_US),
            Err(JointPlantError::InvalidFrame)
        );
        let _ = peer.recv_from(&mut req_buf).unwrap();

        // 3. Matching step_seq (3) with wrong sim_time_us (0 instead of 5_000) fails closed.
        let wrong_time = sample_response(3, 0, 0x0001).encode();
        peer.send_to(&wrong_time, plant_addr).unwrap();
        assert_eq!(
            plant.step_plant(15_000, JOINT_BUS_PERIOD_US),
            Err(JointPlantError::SimTimeMismatch {
                expected_us: 5_000,
                got_us: 0,
            })
        );
        let _ = peer.recv_from(&mut req_buf).unwrap();

        // 4. Future step_seq (99 vs expected 4) fails closed.
        let future_seq = sample_response(99, 5_000, 0x0001).encode();
        peer.send_to(&future_seq, plant_addr).unwrap();
        assert_eq!(
            plant.step_plant(20_000, JOINT_BUS_PERIOD_US),
            Err(JointPlantError::SequenceMismatch {
                expected: 4,
                got: 99,
            })
        );
        let _ = peer.recv_from(&mut req_buf).unwrap();

        // 5. Stale step_seq (2) drained, followed by exact step_seq (5) & sim_time_us (5_000) accepted,
        // and XL430 forces reported trq_nm to exact 0.0 despite non-zero torque in wire response.
        peer.send_to(&sample_response(2, 5_000, 0x0001).encode(), plant_addr)
            .unwrap();
        peer.send_to(&sample_response(5, 5_000, 0x0001).encode(), plant_addr)
            .unwrap();
        let imu = plant.step_plant(25_000, JOINT_BUS_PERIOD_US).unwrap();
        assert!(imu.is_valid_sample());
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        let jt = plant.read_telemetry().unwrap();
        assert_eq!(jt.uptime_us, 25_000);
        assert_eq!(jt.pos_rad[0], 0.25);
        assert_eq!(jt.trq_nm[0], 0.0);

        // 6. Real lockstep round-trip against JointActuatorFixture over loopback UDP.
        let _ = peer.recv_from(&mut req_buf).unwrap();
        let mut fixture =
            JointActuatorFixture::new(ActuatorModel::Xl430PositionServo, 0x0001, [0.0; MAX_JOINTS]);
        let mut cmd = JointBusCommand {
            mode: JointOutputMode::ImpedanceControl,
            active_mask: 0x0001,
            targets: [JointAxisTarget::ZERO; MAX_JOINTS],
        };
        cmd.targets[0] = JointAxisTarget {
            pos_rad: 0.3,
            vel_rad_s: 9.0,
            tau_ff_nm: 12.0,
            kp_scale: 1.5,
            kd_scale: 1.5,
        };
        plant.write_command(&cmd).unwrap();
        let peer_handle = std::thread::spawn(move || {
            let mut buf = [0u8; STEP_REQUEST_LEN];
            let (n, src) = peer.recv_from(&mut buf).unwrap();
            let req = StepRequest::decode(&buf[..n]).unwrap();
            assert_eq!(req.vel_rad_s[0], 0.0);
            assert_eq!(req.tau_ff_nm[0], 0.0);
            assert_eq!(req.kp_scale[0], 0.0);
            assert_eq!(req.kd_scale[0], 0.0);
            let (_, jt, imu) = fixture.step(&req.to_command(), req.now_us, req.dt_us);
            // Match confirmed_sim_time_us (5_000) + dt_us (5_000) = 10_000.
            let resp = StepResponse::from_feedback(req.step_seq, 10_000, &jt, &imu);
            peer.send_to(&resp.encode(), src).unwrap();
        });
        let imu2 = plant.step_plant(30_000, JOINT_BUS_PERIOD_US).unwrap();
        peer_handle.join().unwrap();
        assert!(imu2.is_valid_sample());
        assert_eq!(plant.confirmed_sim_time_us(), 10_000);
        let jt2 = plant.read_telemetry().unwrap();
        assert_eq!(jt2.vbus_mv, XL430_FIXTURE_VBUS_MV);
        assert!(jt2.pos_rad[0] > 0.0);
        assert_eq!(jt2.trq_nm[0], 0.0);
    }

    // spec: sitl-physics / Packed lockstep loopback-UDP external `MuJoCo` stepper contract and closed-loop `bbpolicy` verification
    #[test]
    fn udp_joint_plant_enforces_strict_exchange_deadline_and_unrepresentable_timeout_rejection() {
        // Zero and unrepresentable timeouts fail cleanly without panicking.
        assert_eq!(
            UdpJointPlant::new(
                loopback(0),
                loopback(9101),
                ActuatorModel::MoteusFocImpedance,
                Duration::ZERO,
                JointBusTelemetry::empty(),
            )
            .unwrap_err(),
            JointPlantError::InvalidFeedback
        );
        assert_eq!(
            UdpJointPlant::new(
                loopback(0),
                loopback(9101),
                ActuatorModel::MoteusFocImpedance,
                Duration::MAX,
                JointBusTelemetry::empty(),
            )
            .unwrap_err(),
            JointPlantError::InvalidFeedback
        );

        let peer = UdpSocket::bind(loopback(0)).unwrap();
        let peer_addr = peer.local_addr().unwrap();
        peer.set_read_timeout(Some(Duration::from_millis(500)))
            .unwrap();

        let mut plant = UdpJointPlant::new(
            loopback(0),
            peer_addr,
            ActuatorModel::MoteusFocImpedance,
            Duration::from_millis(12),
            JointBusTelemetry::empty(),
        )
        .unwrap();
        let plant_addr = plant.local_addr().unwrap();

        // 1. On-time matching reply advances confirmed_sim_time_us to 5_000.
        let peer_clone = peer.try_clone().unwrap();
        let h1 = std::thread::spawn(move || {
            let mut buf = [0u8; STEP_REQUEST_LEN];
            let (n, src) = peer_clone.recv_from(&mut buf).unwrap();
            let req = StepRequest::decode(&buf[..n]).unwrap();
            let resp = sample_response(req.step_seq, 5_000, 0x0001);
            peer_clone.send_to(&resp.encode(), src).unwrap();
        });
        let imu1 = plant.step_plant(5_000, JOINT_BUS_PERIOD_US).unwrap();
        h1.join().unwrap();
        assert!(imu1.is_valid_sample());
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        let committed_jt = plant.read_telemetry().unwrap();
        assert_eq!(committed_jt.pos_rad[0], 0.25);

        // 2. Late matching reply arriving right past the 12 ms deadline must time out and leave
        // confirmed_sim_time_us and telemetry unchanged even if OS timeout granularity delivered it.
        let peer_clone = peer.try_clone().unwrap();
        let h2 = std::thread::spawn(move || {
            let mut buf = [0u8; STEP_REQUEST_LEN];
            let (n, src) = peer_clone.recv_from(&mut buf).unwrap();
            let req = StepRequest::decode(&buf[..n]).unwrap();
            std::thread::sleep(Duration::from_millis(16));
            let mut resp = sample_response(req.step_seq, 10_000, 0x0001);
            resp.pos_rad[0] = 0.99;
            peer_clone.send_to(&resp.encode(), src).unwrap();
        });
        let err_late = plant.step_plant(10_000, JOINT_BUS_PERIOD_US).unwrap_err();
        h2.join().unwrap();
        assert_eq!(err_late, JointPlantError::Timeout);
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), committed_jt);

        // 3. Stale traffic followed by a late matching reply also times out with state unchanged.
        // Wait briefly so step 2's late packet is already sitting in the socket buffer as stale seq 2.
        std::thread::sleep(Duration::from_millis(5));
        peer.send_to(&sample_response(1, 5_000, 0x0001).encode(), plant_addr)
            .unwrap();
        let peer_clone = peer.try_clone().unwrap();
        let h3 = std::thread::spawn(move || {
            let mut buf = [0u8; STEP_REQUEST_LEN];
            let (n, src) = peer_clone.recv_from(&mut buf).unwrap();
            let req = StepRequest::decode(&buf[..n]).unwrap();
            std::thread::sleep(Duration::from_millis(16));
            let mut resp = sample_response(req.step_seq, 10_000, 0x0001);
            resp.pos_rad[0] = -0.88;
            peer_clone.send_to(&resp.encode(), src).unwrap();
        });
        let err_stale_late = plant.step_plant(15_000, JOINT_BUS_PERIOD_US).unwrap_err();
        h3.join().unwrap();
        assert_eq!(err_stale_late, JointPlantError::Timeout);
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), committed_jt);
    }

    // spec: sitl-physics / Packed lockstep loopback-UDP external `MuJoCo` stepper contract and closed-loop `bbpolicy` verification
    #[test]
    fn udp_joint_plant_rejects_malformed_socket_replies_and_recovers_on_next_valid_step() {
        let peer = UdpSocket::bind(loopback(0)).unwrap();
        let peer_addr = peer.local_addr().unwrap();
        peer.set_read_timeout(Some(Duration::from_millis(500)))
            .unwrap();

        let mut plant = UdpJointPlant::new(
            loopback(0),
            peer_addr,
            ActuatorModel::MoteusFocImpedance,
            Duration::from_millis(100),
            JointBusTelemetry::empty(),
        )
        .unwrap();

        let exchange = |plant: &mut UdpJointPlant,
                        now_us: u64,
                        make_reply: Box<dyn FnOnce(u64) -> Vec<u8> + Send>| {
            let peer_clone = peer.try_clone().unwrap();
            let h = std::thread::spawn(move || {
                let mut buf = [0u8; STEP_REQUEST_LEN];
                let (n, src) = peer_clone.recv_from(&mut buf).unwrap();
                let req = StepRequest::decode(&buf[..n]).unwrap();
                let reply = make_reply(req.step_seq);
                peer_clone.send_to(&reply, src).unwrap();
            });
            let res = plant.step_plant(now_us, JOINT_BUS_PERIOD_US);
            h.join().unwrap();
            res
        };

        // Baseline valid step (seq 1, sim_time_us = 5_000).
        let imu0 = exchange(
            &mut plant,
            5_000,
            Box::new(|seq| sample_response(seq, 5_000, 0x0001).encode().to_vec()),
        )
        .unwrap();
        assert!(imu0.is_valid_sample());
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        let baseline_jt = plant.read_telemetry().unwrap();

        // Inject each malformed reply class with matching step_seq & sim_time_us = 10_000 over UDP:
        // 1. Bad CRC (1-bit flip in CRC trailer)
        let r_crc = exchange(
            &mut plant,
            10_000,
            Box::new(|seq| {
                let mut b = sample_response(seq, 10_000, 0x0001).encode();
                b[299] ^= 0x01;
                b.to_vec()
            }),
        );
        assert_eq!(r_crc, Err(JointPlantError::InvalidFrame));
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), baseline_jt);

        // 2. Short length (299 B)
        let r_short = exchange(
            &mut plant,
            15_000,
            Box::new(|seq| sample_response(seq, 10_000, 0x0001).encode()[..299].to_vec()),
        );
        assert_eq!(r_short, Err(JointPlantError::InvalidFrame));
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), baseline_jt);

        // 3. Oversized length (301 B)
        let r_over = exchange(
            &mut plant,
            20_000,
            Box::new(|seq| {
                let mut v = sample_response(seq, 10_000, 0x0001).encode().to_vec();
                v.push(0xAA);
                v
            }),
        );
        assert_eq!(r_over, Err(JointPlantError::InvalidFrame));
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), baseline_jt);

        // 4. Invalid imu_read_ok enum (2, valid CRC)
        let r_enum = exchange(
            &mut plant,
            25_000,
            Box::new(|seq| {
                let mut b = sample_response(seq, 10_000, 0x0001).encode();
                b[5] = 2;
                let crc = oracle_crc32c_bitwise(&b[..296]);
                b[296..300].copy_from_slice(&crc.to_le_bytes());
                b.to_vec()
            }),
        );
        assert_eq!(r_enum, Err(JointPlantError::InvalidFrame));
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), baseline_jt);

        // 5. Bad IMU (degenerate quat with imu_read_ok == 1, valid CRC)
        let r_imu = exchange(
            &mut plant,
            30_000,
            Box::new(|seq| {
                let mut resp = sample_response(seq, 10_000, 0x0001);
                resp.quat_wxyz = [0.0; 4];
                resp.encode().to_vec()
            }),
        );
        assert_eq!(r_imu, Err(JointPlantError::InvalidFeedback));
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), baseline_jt);

        // 6. Invalid joint fields (NaN pos and over-range torque, valid CRC)
        let r_nan = exchange(
            &mut plant,
            35_000,
            Box::new(|seq| {
                let mut resp = sample_response(seq, 10_000, 0x0001);
                resp.pos_rad[0] = f32::NAN;
                resp.encode().to_vec()
            }),
        );
        assert_eq!(r_nan, Err(JointPlantError::InvalidFeedback));
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), baseline_jt);

        let r_oor = exchange(
            &mut plant,
            40_000,
            Box::new(|seq| {
                let mut resp = sample_response(seq, 10_000, 0x0001);
                resp.trq_nm[0] = 61.0;
                resp.encode().to_vec()
            }),
        );
        assert_eq!(r_oor, Err(JointPlantError::InvalidFeedback));
        assert_eq!(plant.confirmed_sim_time_us(), 5_000);
        assert_eq!(plant.read_telemetry().unwrap(), baseline_jt);

        // 7. Recovery on the next valid step advances confirmed_sim_time_us to 10_000 and updates telemetry.
        let imu_ok = exchange(
            &mut plant,
            45_000,
            Box::new(|seq| {
                let mut resp = sample_response(seq, 10_000, 0x0001);
                resp.pos_rad[0] = 0.77;
                resp.trq_nm[0] = 6.5;
                resp.encode().to_vec()
            }),
        )
        .unwrap();
        assert!(imu_ok.is_valid_sample());
        assert_eq!(plant.confirmed_sim_time_us(), 10_000);
        let jt_ok = plant.read_telemetry().unwrap();
        assert_eq!(jt_ok.uptime_us, 45_000);
        assert_eq!(jt_ok.pos_rad[0], 0.77);
        assert_eq!(jt_ok.trq_nm[0], 6.5);
    }
}
