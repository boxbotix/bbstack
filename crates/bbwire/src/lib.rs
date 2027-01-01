// SPDX-License-Identifier: Apache-2.0 OR MIT
#![no_std]
#![forbid(unsafe_code)]

pub mod clock_sync;
pub mod frame;
pub mod trunk;

pub use clock_sync::{
    CLOCK_DRIFT_GUARD_US, ClockSync, ClockSyncReject, ClockSyncSample, DEFAULT_MAX_RTT_US,
    DEFAULT_MAX_SLEW_US, DEFAULT_MAX_SYNC_AGE_US, MAX_CLOCK_SKEW_PPM,
    scale_interval_upper_bound_us, skew_bound_us,
};
pub use frame::{
    CompanionFrameDecoder, DecodeError, EncodeError, MAX_COBS_BODY_LEN, MAX_RAW_PAYLOAD_LEN,
    MAX_UNSTUFFED_LEN, MAX_WIRE_FRAME_LEN, McuFrameDecoder, WIRE_CRC_LEN, WIRE_HEADER_LEN,
    decode_companion_frame, decode_mcu_frame, encode_companion_frame, encode_mcu_frame,
    encode_raw_payload_with_header,
};
pub use trunk::{
    BOOT_ENTROPY_DEADLINE_US, BOOT_ENTROPY_MAX_POLLS, BOOT_ENTROPY_MAX_RESETS, BootEntropyError,
    BootEntropyPoll, BootEntropySource, DEFAULT_HELLO_INTERVAL_US, DEFAULT_PENDING_PONGS,
    DEFAULT_TRUNK_BAUD, MAX_TRUNK_BAUD, MIN_TRUNK_BAUD, McuTrunkEndpoint, SESSION_SEQ_RESET_US,
    TrunkRxStep, collect_bounded_boot_entropy, derive_boot_session_nonce, is_valid_trunk_baud,
};

use serde::{Deserialize, Serialize};

const fn parse_u32_dec(s: &str) -> u32 {
    let bytes = s.as_bytes();
    let mut acc: u32 = 0;
    let mut i = 0usize;
    while i < bytes.len() {
        let digit = bytes[i].wrapping_sub(b'0');
        assert!(digit < 10, "invalid decimal digit in u32 env");
        acc = acc
            .checked_mul(10)
            .expect("u32 overflow")
            .checked_add(digit as u32)
            .expect("u32 overflow");
        i += 1;
    }
    acc
}

const fn parse_u64_dec(s: &str) -> u64 {
    let bytes = s.as_bytes();
    let mut acc: u64 = 0;
    let mut i = 0usize;
    while i < bytes.len() {
        let digit = bytes[i].wrapping_sub(b'0');
        assert!(digit < 10, "invalid decimal digit in u64 env");
        acc = acc
            .checked_mul(10)
            .expect("u64 overflow")
            .checked_add(digit as u64)
            .expect("u64 overflow");
        i += 1;
    }
    acc
}

/// Wire framing protocol version carried at byte `0` of the pre-deserialize header.
pub const WIRE_PROTOCOL_VERSION: u8 = 8;

/// Boot parameters failed to load (`ParamLoadStatus != Loaded` / `CommandMux` unloaded).
pub const ARM_BLOCKER_PARAMS_NOT_LOADED: u16 = 1 << 0;
/// Complete MCU stationarity (`StationaryDetector` and, on legged domains, `JointBus`) is not met.
pub const ARM_BLOCKER_VEHICLE_NOT_STATIONARY: u16 = 1 << 1;
/// `RcPolicy::Required` only: no fresh, finite, `LQ > 0` RC link snapshot.
pub const ARM_BLOCKER_RC_LINK_LOST: u16 = 1 << 2;
/// `RcPolicy::Required` only: fresh RC propulsion axis is outside the neutral idle band.
pub const ARM_BLOCKER_RC_PROPULSION_NOT_IDLE: u16 = 1 << 3;
/// `RcPolicy::Required` only: fresh RC arm switch is high without a prior clean disarm.
pub const ARM_BLOCKER_RC_ARM_SWITCH_HOT: u16 = 1 << 4;
/// `RcPolicy::Optional` only: companion has not sent `CompanionMode::Disarmed` since boot/disarm.
pub const ARM_BLOCKER_MISSING_PRIOR_COMPANION_DISARM: u16 = 1 << 5;
/// Fresh RC link holds `arm_switch_active == false` (normal disarmed position under
/// `RcPolicy::Required`; active `NetworkArmReject::RcSwitchVeto` under `RcPolicy::Optional`).
pub const ARM_BLOCKER_RC_ARM_SWITCH_LOW: u16 = 1 << 6;
/// Command source is not neutral (`Required`: fresh RC without override and no fresh neutral
/// companion command; `Optional`: fresh RC override active or no fresh neutral companion command).
pub const ARM_BLOCKER_COMPANION_SETPOINT_NOT_NEUTRAL: u16 = 1 << 7;
/// `RcPolicy::Required` only: fresh RC is low and idle, awaiting a fresh clean low RC frame after
/// a latch reset (e.g., `AutonomousAction::Disarm`, `set_domain`, or `set_rc_policy`).
pub const ARM_BLOCKER_RC_CLEAN_DISARM_PENDING: u16 = 1 << 8;
/// Bitmask of all defined Wire v8 `arm_blockers` bits (`0..=8`; reserved bits `9..=15` must be 0).
pub const ARM_BLOCKER_KNOWN_MASK: u16 = 0x01FF;

/// Maximum joint count supported by fixed-LE `JointBus` wire frames (`16` axes).
pub const MAX_JOINTS: usize = 16;

/// Fixed little-endian byte length of one 16-axis `i16` joint slab (`16 * 2 = 32` bytes).
pub const JOINT_SLAB_BYTES: usize = MAX_JOINTS * 2;

/// Symmetric full-scale joint position range (`±2π rad` mapped across `±32767`).
pub const JOINT_POS_MAX_RAD: f32 = core::f32::consts::TAU;

/// Symmetric full-scale joint velocity range (`±60.0 rad/s` mapped across `±32767`).
pub const JOINT_VEL_MAX_RAD_S: f32 = 60.0;

/// Symmetric full-scale joint torque range (`±60.0 N·m` mapped across `±32767`).
pub const JOINT_TRQ_MAX_NM: f32 = 60.0;

/// Maximum PD gain scale multiplier (`0..=255` -> `0.0..=2.0x`).
pub const JOINT_GAIN_SCALE_MAX: f32 = 2.0;

/// Deterministic 32-bit Castagnoli `CRC-32C` fingerprint of the canonical `bbwire` type definitions,
/// generated at compile time by `crates/bbwire/build.rs` and checked before `postcard` deserialization.
pub const WIRE_SCHEMA_HASH: u32 = parse_u32_dec(env!("BBWIRE_SCHEMA_HASH_DEC"));

/// Deterministic non-zero 64-bit package + revision + schema build identifier advertised in [`HelloFrame`].
pub const WIRE_BUILD_ID: u64 = parse_u64_dec(env!("BBWIRE_BUILD_ID_DEC"));

/// Physical link direction carried at byte `1` of the pre-deserialize header so echoed frames can
/// never be decoded or refresh peer liveness on the originating endpoint.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WireDirection {
    CompanionToMcu = 1,
    McuToCompanion = 2,
}

impl WireDirection {
    #[inline]
    #[must_use]
    pub const fn as_byte(self) -> u8 {
        self as u8
    }

    #[inline]
    #[must_use]
    pub const fn from_byte(raw: u8) -> Option<Self> {
        match raw {
            1 => Some(Self::CompanionToMcu),
            2 => Some(Self::McuToCompanion),
            _ => None,
        }
    }
}

/// Half-ring `u32` sequence comparison (`0 < candidate.wrapping_sub(last_seen) <= 0x7FFF_FFFF`).
#[inline]
#[must_use]
pub const fn seq_is_newer(candidate: u32, last_seen: u32) -> bool {
    let delta = candidate.wrapping_sub(last_seen);
    delta != 0 && delta <= 0x7FFF_FFFF
}

// BEGIN_WIRE_SCHEMA
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleDomain {
    Quadcopter,
    Rover,
    SurfaceBoat,
    Biped,
    Quadruped,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LeggedJointTargets {
    pub active_mask: u16,
    pub pos_le: [u8; 32],
    pub vel_le: [u8; 32],
    pub trq_le: [u8; 32],
    pub kp_scale: [u8; 16],
    pub kd_scale: [u8; 16],
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CompanionCommand {
    pub seq: u32,
    pub mcu_session_nonce: u32,
    pub producer_mcu_us: u64,
    pub source_age_us: u64,
    pub mode: CompanionMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CompanionMode {
    Disarmed,
    TeleopVelocity {
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    AutonomousVelocity {
        vx_m_s: f32,
        vy_m_s: f32,
        vz_m_s: f32,
        yaw_rate_rad_s: f32,
    },
    HoldPosition,
    LeggedJointTargets(LeggedJointTargets),
    BellyFlopPerch,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ControlAuthority {
    DirectCrsfOverride,
    CompanionTeleop,
    CompanionAutonomous,
    McuFailsafe,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum ImuTelemetry {
    Unavailable,
    Sample {
        sample_mcu_us: u64,
        latest_read_ok: bool,
        body_rates_rad_s: [f32; 3],
        accel_body_m_s2: [f32; 3],
        temp_c: f32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ParamLoadStatus {
    Loaded,
    UnsupportedNewerVersion,
    CorruptUnrecovered,
    FlashReadFailed,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct McuTelemetry {
    pub uptime_us: u64,
    pub domain: Option<VehicleDomain>,
    pub param_status: ParamLoadStatus,
    pub active_authority: ControlAuthority,
    pub armed: bool,
    pub arm_blockers: u16,
    pub quat_wxyz: [f32; 4],
    pub imu: ImuTelemetry,
    pub imu_fault_count: u32,
    pub loop_dt_us: u16,
    pub max_loop_dt_us: u16,
    pub failsafe_count: u32,
    pub crc_error_count: u32,
    pub schema_mismatch_count: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ParamSnapshotValues {
    pub gyro_bias_rad_s: [f32; 3],
    pub accel_bias_m_s2: [f32; 3],
    pub accel_scale: [f32; 3],
    pub imu_rotation: u8,
    pub vehicle_domain: u8,
    pub actuator_pwm_hz: u16,
    pub rc_receiver_mode: u8,
    pub rc_policy: u8,
    pub trunk_baud: u8,
    pub gains: [f32; 20],
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ParamSnapshot {
    pub session_nonce: u32,
    pub param_status: ParamLoadStatus,
    pub generation: u32,
    pub values: Option<ParamSnapshotValues>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct JointTelemetry {
    pub uptime_us: u64,
    pub active_mask: u16,
    pub pos_le: [u8; 32],
    pub vel_le: [u8; 32],
    pub trq_le: [u8; 32],
    pub kp_scale: [u8; 16],
    pub kd_scale: [u8; 16],
    pub vbus_mv: [u16; 2],
    pub temp_c: [i8; 16],
    pub fault: [u8; 16],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PingFrame {
    pub ping_seq: u32,
    pub t1_companion_tx_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PongFrame {
    pub ping_seq: u32,
    pub t1_companion_tx_us: u64,
    pub t2_mcu_rx_us: u64,
    pub t3_mcu_tx_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ArmRequestFrame {
    pub seq: u32,
    pub mcu_session_nonce: u32,
    pub timestamp_us: u64,
    pub sync_ping_seq: u32,
    pub sync_t3_mcu_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct HelloFrame {
    pub wire_version: u8,
    pub schema_hash: u32,
    pub build_id: u64,
    pub session_nonce: u32,
    pub last_arm_seq: Option<u32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CompanionFrame {
    Command(CompanionCommand),
    Ping(PingFrame),
    Hello(HelloFrame),
    ArmRequest(ArmRequestFrame),
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum McuFrame {
    Telemetry(McuTelemetry),
    Pong(PongFrame),
    Hello(HelloFrame),
    JointTelemetry(JointTelemetry),
    ParamSnapshot(ParamSnapshot),
}
// END_WIRE_SCHEMA

/// Packs `16` signed `i16` joint samples into an invariant `32`-byte little-endian slab.
#[must_use]
pub const fn pack_i16_slab_le(values: &[i16; MAX_JOINTS]) -> [u8; JOINT_SLAB_BYTES] {
    let mut slab = [0u8; JOINT_SLAB_BYTES];
    let mut i = 0;
    while i < MAX_JOINTS {
        let le = values[i].to_le_bytes();
        slab[2 * i] = le[0];
        slab[2 * i + 1] = le[1];
        i += 1;
    }
    slab
}

/// Unpacks an invariant `32`-byte little-endian slab into `16` signed `i16` joint samples.
#[must_use]
pub const fn unpack_i16_slab_le(slab: &[u8; JOINT_SLAB_BYTES]) -> [i16; MAX_JOINTS] {
    let mut values = [0i16; MAX_JOINTS];
    let mut i = 0;
    while i < MAX_JOINTS {
        values[i] = i16::from_le_bytes([slab[2 * i], slab[2 * i + 1]]);
        i += 1;
    }
    values
}

#[inline]
fn quantize_signed_i16(value: f32, full_scale: f32) -> Option<i16> {
    if !value.is_finite() || value < -full_scale || value > full_scale {
        return None;
    }
    if value == 0.0 {
        return Some(0);
    }
    let scaled = (f64::from(value) / f64::from(full_scale)) * 32_767.0;
    let rounded = if scaled >= 0.0 {
        (scaled + 0.5) as i32
    } else {
        (scaled - 0.5) as i32
    };
    Some(rounded.clamp(-32_767, 32_767) as i16)
}

#[inline]
fn dequantize_signed_i16(raw: i16, full_scale: f32) -> f32 {
    if raw == i16::MIN {
        return -full_scale;
    }
    if raw == i16::MAX {
        return full_scale;
    }
    if raw == 0 {
        return 0.0;
    }
    let val = ((f64::from(raw) / 32_767.0) * f64::from(full_scale)) as f32;
    val.clamp(-full_scale, full_scale)
}

/// Quantizes a joint angle in `[-2π, +2π]` rad onto `[-32767, +32767]`, rejecting non-finite and
/// out-of-range inputs.
#[inline]
#[must_use]
pub fn quantize_joint_pos_rad(pos_rad: f32) -> Option<i16> {
    quantize_signed_i16(pos_rad, JOINT_POS_MAX_RAD)
}

/// Decodes a quantized joint angle onto `[-2π, +2π]` rad, clamping `i16::MIN` (`-32768`) to `-2π`.
#[inline]
#[must_use]
pub fn dequantize_joint_pos_rad(raw: i16) -> f32 {
    dequantize_signed_i16(raw, JOINT_POS_MAX_RAD)
}

/// Quantizes a joint velocity in `[-60.0, +60.0]` rad/s onto `[-32767, +32767]`, rejecting
/// non-finite and out-of-range inputs.
#[inline]
#[must_use]
pub fn quantize_joint_vel_rad_s(vel_rad_s: f32) -> Option<i16> {
    quantize_signed_i16(vel_rad_s, JOINT_VEL_MAX_RAD_S)
}

/// Decodes a quantized joint velocity onto `[-60.0, +60.0]` rad/s, clamping `-32768` to `-60.0`.
#[inline]
#[must_use]
pub fn dequantize_joint_vel_rad_s(raw: i16) -> f32 {
    dequantize_signed_i16(raw, JOINT_VEL_MAX_RAD_S)
}

/// Quantizes a joint torque in `[-60.0, +60.0]` N·m onto `[-32767, +32767]`, rejecting non-finite
/// and out-of-range inputs.
#[inline]
#[must_use]
pub fn quantize_joint_trq_nm(trq_nm: f32) -> Option<i16> {
    quantize_signed_i16(trq_nm, JOINT_TRQ_MAX_NM)
}

/// Decodes a quantized joint torque onto `[-60.0, +60.0]` N·m, clamping `-32768` to `-60.0`.
#[inline]
#[must_use]
pub fn dequantize_joint_trq_nm(raw: i16) -> f32 {
    dequantize_signed_i16(raw, JOINT_TRQ_MAX_NM)
}

/// Quantizes a PD gain scale in `[0.0, 2.0]` onto `0..=255`, rejecting non-finite and out-of-range
/// inputs.
#[inline]
#[must_use]
pub fn quantize_gain_scale(scale: f32) -> Option<u8> {
    if !scale.is_finite() || !(0.0..=JOINT_GAIN_SCALE_MAX).contains(&scale) {
        return None;
    }
    if scale == 0.0 {
        return Some(0);
    }
    let scaled = (f64::from(scale) / f64::from(JOINT_GAIN_SCALE_MAX)) * 255.0;
    Some(((scaled + 0.5) as u16).min(255) as u8)
}

/// Decodes a `u8` PD gain scale (`0..=255`) onto `[0.0, 2.0]`.
#[inline]
#[must_use]
pub fn dequantize_gain_scale(raw: u8) -> f32 {
    if raw == 0 {
        return 0.0;
    }
    if raw == u8::MAX {
        return JOINT_GAIN_SCALE_MAX;
    }
    ((f64::from(raw) / 255.0) * f64::from(JOINT_GAIN_SCALE_MAX)) as f32
}

impl LeggedJointTargets {
    /// Quantizes physical 16-axis arrays into fixed-LE wire slabs, returning `None` if any element
    /// is non-finite or out of range.
    #[must_use]
    pub fn from_physical(
        active_mask: u16,
        pos_rad: &[f32; MAX_JOINTS],
        vel_rad_s: &[f32; MAX_JOINTS],
        trq_nm: &[f32; MAX_JOINTS],
        kp_scale: &[f32; MAX_JOINTS],
        kd_scale: &[f32; MAX_JOINTS],
    ) -> Option<Self> {
        let mut pos_q = [0i16; MAX_JOINTS];
        let mut vel_q = [0i16; MAX_JOINTS];
        let mut trq_q = [0i16; MAX_JOINTS];
        let mut kp_q = [0u8; MAX_JOINTS];
        let mut kd_q = [0u8; MAX_JOINTS];
        for i in 0..MAX_JOINTS {
            pos_q[i] = quantize_joint_pos_rad(pos_rad[i])?;
            vel_q[i] = quantize_joint_vel_rad_s(vel_rad_s[i])?;
            trq_q[i] = quantize_joint_trq_nm(trq_nm[i])?;
            kp_q[i] = quantize_gain_scale(kp_scale[i])?;
            kd_q[i] = quantize_gain_scale(kd_scale[i])?;
        }
        Some(Self {
            active_mask,
            pos_le: pack_i16_slab_le(&pos_q),
            vel_le: pack_i16_slab_le(&vel_q),
            trq_le: pack_i16_slab_le(&trq_q),
            kp_scale: kp_q,
            kd_scale: kd_q,
        })
    }

    #[must_use]
    pub fn pos_rad(&self) -> [f32; MAX_JOINTS] {
        unpack_i16_slab_le(&self.pos_le).map(dequantize_joint_pos_rad)
    }

    #[must_use]
    pub fn vel_rad_s(&self) -> [f32; MAX_JOINTS] {
        unpack_i16_slab_le(&self.vel_le).map(dequantize_joint_vel_rad_s)
    }

    #[must_use]
    pub fn trq_nm(&self) -> [f32; MAX_JOINTS] {
        unpack_i16_slab_le(&self.trq_le).map(dequantize_joint_trq_nm)
    }

    #[must_use]
    pub fn kp_scale_f32(&self) -> [f32; MAX_JOINTS] {
        self.kp_scale.map(dequantize_gain_scale)
    }

    #[must_use]
    pub fn kd_scale_f32(&self) -> [f32; MAX_JOINTS] {
        self.kd_scale.map(dequantize_gain_scale)
    }
}

impl JointTelemetry {
    /// Quantizes physical 16-axis telemetry arrays into fixed-LE wire slabs, returning `None` if
    /// any element is non-finite or out of range.
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub fn from_physical(
        uptime_us: u64,
        active_mask: u16,
        pos_rad: &[f32; MAX_JOINTS],
        vel_rad_s: &[f32; MAX_JOINTS],
        trq_nm: &[f32; MAX_JOINTS],
        kp_scale: &[f32; MAX_JOINTS],
        kd_scale: &[f32; MAX_JOINTS],
        vbus_mv: [u16; 2],
        temp_c: [i8; MAX_JOINTS],
        fault: [u8; MAX_JOINTS],
    ) -> Option<Self> {
        let mut pos_q = [0i16; MAX_JOINTS];
        let mut vel_q = [0i16; MAX_JOINTS];
        let mut trq_q = [0i16; MAX_JOINTS];
        let mut kp_q = [0u8; MAX_JOINTS];
        let mut kd_q = [0u8; MAX_JOINTS];
        for i in 0..MAX_JOINTS {
            pos_q[i] = quantize_joint_pos_rad(pos_rad[i])?;
            vel_q[i] = quantize_joint_vel_rad_s(vel_rad_s[i])?;
            trq_q[i] = quantize_joint_trq_nm(trq_nm[i])?;
            kp_q[i] = quantize_gain_scale(kp_scale[i])?;
            kd_q[i] = quantize_gain_scale(kd_scale[i])?;
        }
        Some(Self {
            uptime_us,
            active_mask,
            pos_le: pack_i16_slab_le(&pos_q),
            vel_le: pack_i16_slab_le(&vel_q),
            trq_le: pack_i16_slab_le(&trq_q),
            kp_scale: kp_q,
            kd_scale: kd_q,
            vbus_mv,
            temp_c,
            fault,
        })
    }

    #[must_use]
    pub fn pos_rad(&self) -> [f32; MAX_JOINTS] {
        unpack_i16_slab_le(&self.pos_le).map(dequantize_joint_pos_rad)
    }

    #[must_use]
    pub fn vel_rad_s(&self) -> [f32; MAX_JOINTS] {
        unpack_i16_slab_le(&self.vel_le).map(dequantize_joint_vel_rad_s)
    }

    #[must_use]
    pub fn trq_nm(&self) -> [f32; MAX_JOINTS] {
        unpack_i16_slab_le(&self.trq_le).map(dequantize_joint_trq_nm)
    }

    #[must_use]
    pub fn kp_scale_f32(&self) -> [f32; MAX_JOINTS] {
        self.kp_scale.map(dequantize_gain_scale)
    }

    #[must_use]
    pub fn kd_scale_f32(&self) -> [f32; MAX_JOINTS] {
        self.kd_scale.map(dequantize_gain_scale)
    }
}

impl ImuTelemetry {
    /// Returns `true` iff a sample is present and all 7 inertial and temperature `f32` values are finite.
    #[inline]
    #[must_use]
    pub fn is_finite_sample(&self) -> bool {
        match self {
            Self::Unavailable => false,
            Self::Sample {
                body_rates_rad_s,
                accel_body_m_s2,
                temp_c,
                ..
            } => {
                body_rates_rad_s[0].is_finite()
                    && body_rates_rad_s[1].is_finite()
                    && body_rates_rad_s[2].is_finite()
                    && accel_body_m_s2[0].is_finite()
                    && accel_body_m_s2[1].is_finite()
                    && accel_body_m_s2[2].is_finite()
                    && temp_c.is_finite()
            }
        }
    }
}

impl McuTelemetry {
    /// Returns `true` iff `domain` is `Some(_)` when and only when `param_status` is
    /// [`ParamLoadStatus::Loaded`].
    #[inline]
    #[must_use]
    pub const fn has_consistent_domain_status(&self) -> bool {
        matches!(self.param_status, ParamLoadStatus::Loaded) == self.domain.is_some()
    }

    /// Returns `true` iff no reserved bits (`9..=15`) are set in [`Self::arm_blockers`].
    #[inline]
    #[must_use]
    pub const fn has_valid_arm_blockers(&self) -> bool {
        (self.arm_blockers & !ARM_BLOCKER_KNOWN_MASK) == 0
    }

    /// Returns `(sample_age_us, body_rates_rad_s)` when `self.imu` is [`ImuTelemetry::Sample`],
    /// `sample_mcu_us <= self.uptime_us`, `self.uptime_us - sample_mcu_us <= max_age_us`, and all
    /// sample floats are finite.
    #[inline]
    #[must_use]
    pub fn fresh_body_rates(&self, max_age_us: u64) -> Option<(u64, [f32; 3])> {
        if !self.imu.is_finite_sample() {
            return None;
        }
        match self.imu {
            ImuTelemetry::Unavailable => None,
            ImuTelemetry::Sample {
                sample_mcu_us,
                body_rates_rad_s,
                ..
            } => {
                let age_us = self.uptime_us.checked_sub(sample_mcu_us)?;
                (age_us <= max_age_us).then_some((age_us, body_rates_rad_s))
            }
        }
    }
}

impl ParamSnapshotValues {
    /// Returns `true` iff every scalar enum discriminant, PWM rate, calibration float, and
    /// `DomainGains` entry (including sub-hover quad descent bounds `0 < descent <= max_descent < hover < 1`)
    /// is finite and within valid `BBPM` v2 bounds.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.gyro_bias_rad_s.iter().all(|v| v.is_finite())
            && self.accel_bias_m_s2.iter().all(|v| v.is_finite())
            && self.accel_scale.iter().all(|v| v.is_finite() && *v > 0.0)
            && self.imu_rotation <= 1
            && self.vehicle_domain <= 4
            && self.actuator_pwm_hz >= 50
            && self.rc_receiver_mode <= 3
            && self.rc_policy <= 1
            && self.trunk_baud <= 1
            && self.gains.iter().all(|v| v.is_finite() && *v > 0.0)
            && self.gains[0] < 1.0
            && self.gains[1] <= self.gains[2]
            && self.gains[2] < self.gains[0]
    }

    /// Bitwise equality across all 35 active parameter fields (including IEEE-754 float bit
    /// patterns) so `-0.0` vs `+0.0` or `NaN` never misbehaves in change-coalescing checks.
    #[must_use]
    pub fn bits_eq(&self, other: &Self) -> bool {
        self.gyro_bias_rad_s.map(f32::to_bits) == other.gyro_bias_rad_s.map(f32::to_bits)
            && self.accel_bias_m_s2.map(f32::to_bits) == other.accel_bias_m_s2.map(f32::to_bits)
            && self.accel_scale.map(f32::to_bits) == other.accel_scale.map(f32::to_bits)
            && self.imu_rotation == other.imu_rotation
            && self.vehicle_domain == other.vehicle_domain
            && self.actuator_pwm_hz == other.actuator_pwm_hz
            && self.rc_receiver_mode == other.rc_receiver_mode
            && self.rc_policy == other.rc_policy
            && self.trunk_baud == other.trunk_baud
            && self.gains.map(f32::to_bits) == other.gains.map(f32::to_bits)
    }
}

impl ParamSnapshot {
    /// Returns `true` iff `values` is `Some(_)` when and only when `param_status` is
    /// [`ParamLoadStatus::Loaded`].
    #[inline]
    #[must_use]
    pub const fn has_consistent_status(&self) -> bool {
        matches!(self.param_status, ParamLoadStatus::Loaded) == self.values.is_some()
    }

    /// Returns `true` iff status/values match and, when `Loaded`, generation lies in `1..u32::MAX`
    /// and every active field passes [`ParamSnapshotValues::is_valid`].
    #[must_use]
    pub fn has_valid_payload(&self) -> bool {
        if !self.has_consistent_status() {
            return false;
        }
        match &self.values {
            Some(v) => self.generation != 0 && self.generation != u32::MAX && v.is_valid(),
            None => true,
        }
    }

    /// Returns `true` iff `session_nonce != 0` and [`Self::has_valid_payload`] holds.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.session_nonce != 0 && self.has_valid_payload()
    }

    /// Bitwise content equality ignoring `session_nonce` (used by [`McuTrunkEndpoint`] to detect
    /// parameter changes and coalesce pending snapshot transmissions).
    #[must_use]
    pub fn content_eq(&self, other: &Self) -> bool {
        self.param_status == other.param_status
            && self.generation == other.generation
            && match (&self.values, &other.values) {
                (Some(a), Some(b)) => a.bits_eq(b),
                (None, None) => true,
                _ => false,
            }
    }

    /// Returns the expected [`McuTelemetry::domain`] corresponding to this snapshot:
    /// `Some(domain)` when `param_status` is [`ParamLoadStatus::Loaded`] with a valid
    /// `values.vehicle_domain`, or `None` for non-`Loaded` failure snapshots.
    #[must_use]
    pub const fn expected_domain(&self) -> Option<VehicleDomain> {
        if !matches!(self.param_status, ParamLoadStatus::Loaded) {
            return None;
        }
        let Some(values) = self.values else {
            return None;
        };
        match values.vehicle_domain {
            0 => Some(VehicleDomain::Quadcopter),
            1 => Some(VehicleDomain::Rover),
            2 => Some(VehicleDomain::SurfaceBoat),
            3 => Some(VehicleDomain::Biped),
            4 => Some(VehicleDomain::Quadruped),
            _ => None,
        }
    }
}

impl HelloFrame {
    #[inline]
    #[must_use]
    pub const fn current(session_nonce: u32) -> Self {
        Self::current_with_arm_seq(session_nonce, None)
    }

    #[inline]
    #[must_use]
    pub const fn current_with_arm_seq(session_nonce: u32, last_arm_seq: Option<u32>) -> Self {
        Self {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: WIRE_SCHEMA_HASH,
            build_id: WIRE_BUILD_ID,
            session_nonce,
            last_arm_seq,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Independent bitwise Castagnoli `CRC-32C` (`0x82F6_3B78` reflected polynomial) oracle.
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

    /// Independent Cheshire & Baker (1999) COBS + `0x00` encoder oracle.
    fn oracle_cobs_frame(unstuffed: &[u8], out: &mut [u8; MAX_WIRE_FRAME_LEN]) -> usize {
        let mut read_idx = 0usize;
        let mut write_idx = 1usize;
        let mut code_idx = 0usize;
        let mut code: u8 = 1;

        while read_idx < unstuffed.len() {
            let b = unstuffed[read_idx];
            if b == 0 {
                out[code_idx] = code;
                code = 1;
                code_idx = write_idx;
                write_idx += 1;
            } else {
                out[write_idx] = b;
                write_idx += 1;
                code += 1;
                if code == 0xFF && read_idx + 1 < unstuffed.len() {
                    out[code_idx] = code;
                    code = 1;
                    code_idx = write_idx;
                    write_idx += 1;
                }
            }
            read_idx += 1;
        }
        out[code_idx] = code;
        out[write_idx] = 0x00;
        write_idx + 1
    }

    fn assert_matches_oracle_wire(
        actual_wire: &[u8],
        direction: WireDirection,
        expected_postcard_payload: &[u8],
    ) {
        let mut unstuffed = [0u8; MAX_UNSTUFFED_LEN];
        unstuffed[0] = WIRE_PROTOCOL_VERSION;
        unstuffed[1] = direction.as_byte();
        unstuffed[2..6].copy_from_slice(&WIRE_SCHEMA_HASH.to_le_bytes());
        let payload_end = 6 + expected_postcard_payload.len();
        unstuffed[6..payload_end].copy_from_slice(expected_postcard_payload);
        let crc = oracle_crc32c_bitwise(&unstuffed[..payload_end]);
        let total_unstuffed = payload_end + 4;
        unstuffed[payload_end..total_unstuffed].copy_from_slice(&crc.to_le_bytes());

        let mut expected_wire = [0u8; MAX_WIRE_FRAME_LEN];
        let expected_wire_len =
            oracle_cobs_frame(&unstuffed[..total_unstuffed], &mut expected_wire);
        assert_eq!(actual_wire, &expected_wire[..expected_wire_len]);
    }

    fn sample_companion_frames() -> [CompanionFrame; 4] {
        [
            CompanionFrame::Command(CompanionCommand {
                seq: 1,
                mcu_session_nonce: 1,
                producer_mcu_us: 100_000,
                source_age_us: 0,
                mode: CompanionMode::TeleopVelocity {
                    vx_m_s: 1.25,
                    vy_m_s: -0.5,
                    vz_m_s: 0.0,
                    yaw_rate_rad_s: 0.35,
                },
            }),
            CompanionFrame::Ping(PingFrame {
                ping_seq: 7,
                t1_companion_tx_us: 110_000,
            }),
            CompanionFrame::Hello(HelloFrame {
                wire_version: WIRE_PROTOCOL_VERSION,
                schema_hash: WIRE_SCHEMA_HASH,
                build_id: WIRE_BUILD_ID,
                session_nonce: 42,
                last_arm_seq: None,
            }),
            CompanionFrame::ArmRequest(ArmRequestFrame {
                seq: 1,
                mcu_session_nonce: 99,
                timestamp_us: 120_000,
                sync_ping_seq: 7,
                sync_t3_mcu_us: 115_000,
            }),
        ]
    }

    fn sample_mcu_frames() -> [McuFrame; 3] {
        [
            McuFrame::Telemetry(McuTelemetry {
                uptime_us: 104_000,
                domain: Some(VehicleDomain::SurfaceBoat),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::CompanionTeleop,
                armed: true,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Sample {
                    sample_mcu_us: 104_000,
                    latest_read_ok: true,
                    body_rates_rad_s: [0.01, -0.02, 0.15],
                    accel_body_m_s2: [0.1, 0.0, -9.806_65],
                    temp_c: 31.25,
                },
                imu_fault_count: 4,
                loop_dt_us: 1_000,
                max_loop_dt_us: 1_120,
                failsafe_count: 1,
                crc_error_count: 3,
                schema_mismatch_count: 2,
            }),
            McuFrame::Pong(PongFrame {
                ping_seq: 7,
                t1_companion_tx_us: 110_000,
                t2_mcu_rx_us: 610_180,
                t3_mcu_tx_us: 610_210,
            }),
            McuFrame::Hello(HelloFrame::current(99)),
        ]
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn golden_bytes_for_every_enum_variant_and_pinned_schema_hash() {
        // Recompute canonical schema hash via independent bitwise CRC-32C oracle so reordering or
        // mutating any enum variant or struct field fails both `WIRE_SCHEMA_HASH` and per-variant bytes!
        const CANONICAL_NORMALIZED_SCHEMA: &[u8] = concat!(
            "bbwire-schema-v2:",
            "pubenumVehicleDomain{Quadcopter,Rover,SurfaceBoat,Biped,Quadruped,}",
            "pubstructLeggedJointTargets{pubactive_mask:u16,pubpos_le:[u8;32],pubvel_le:[u8;32],pubtrq_le:[u8;32],pubkp_scale:[u8;16],pubkd_scale:[u8;16],}",
            "pubstructCompanionCommand{pubseq:u32,pubmcu_session_nonce:u32,pubproducer_mcu_us:u64,pubsource_age_us:u64,pubmode:CompanionMode,}",
            "pubenumCompanionMode{Disarmed,",
            "TeleopVelocity{vx_m_s:f32,vy_m_s:f32,vz_m_s:f32,yaw_rate_rad_s:f32,},",
            "AutonomousVelocity{vx_m_s:f32,vy_m_s:f32,vz_m_s:f32,yaw_rate_rad_s:f32,},",
            "HoldPosition,LeggedJointTargets(LeggedJointTargets),BellyFlopPerch,}",
            "pubenumControlAuthority{DirectCrsfOverride,CompanionTeleop,CompanionAutonomous,McuFailsafe,}",
            "pubenumImuTelemetry{Unavailable,",
            "Sample{sample_mcu_us:u64,latest_read_ok:bool,body_rates_rad_s:[f32;3],accel_body_m_s2:[f32;3],temp_c:f32,},}",
            "pubenumParamLoadStatus{Loaded,UnsupportedNewerVersion,CorruptUnrecovered,FlashReadFailed,}",
            "pubstructMcuTelemetry{pubuptime_us:u64,pubdomain:Option<VehicleDomain>,",
            "pubparam_status:ParamLoadStatus,",
            "pubactive_authority:ControlAuthority,pubarmed:bool,pubarm_blockers:u16,pubquat_wxyz:[f32;4],",
            "pubimu:ImuTelemetry,pubimu_fault_count:u32,publoop_dt_us:u16,",
            "pubmax_loop_dt_us:u16,pubfailsafe_count:u32,pubcrc_error_count:u32,pubschema_mismatch_count:u32,}",
            "pubstructParamSnapshotValues{pubgyro_bias_rad_s:[f32;3],pubaccel_bias_m_s2:[f32;3],pubaccel_scale:[f32;3],pubimu_rotation:u8,pubvehicle_domain:u8,pubactuator_pwm_hz:u16,pubrc_receiver_mode:u8,pubrc_policy:u8,pubtrunk_baud:u8,pubgains:[f32;20],}",
            "pubstructParamSnapshot{pubsession_nonce:u32,pubparam_status:ParamLoadStatus,pubgeneration:u32,pubvalues:Option<ParamSnapshotValues>,}",
            "pubstructJointTelemetry{pubuptime_us:u64,pubactive_mask:u16,pubpos_le:[u8;32],pubvel_le:[u8;32],pubtrq_le:[u8;32],pubkp_scale:[u8;16],pubkd_scale:[u8;16],pubvbus_mv:[u16;2],pubtemp_c:[i8;16],pubfault:[u8;16],}",
            "pubstructPingFrame{pubping_seq:u32,pubt1_companion_tx_us:u64,}",
            "pubstructPongFrame{pubping_seq:u32,pubt1_companion_tx_us:u64,pubt2_mcu_rx_us:u64,pubt3_mcu_tx_us:u64,}",
            "pubstructArmRequestFrame{pubseq:u32,pubmcu_session_nonce:u32,pubtimestamp_us:u64,pubsync_ping_seq:u32,pubsync_t3_mcu_us:u64,}",
            "pubstructHelloFrame{pubwire_version:u8,pubschema_hash:u32,pubbuild_id:u64,pubsession_nonce:u32,publast_arm_seq:Option<u32>,}",
            "pubenumCompanionFrame{Command(CompanionCommand),Ping(PingFrame),Hello(HelloFrame),ArmRequest(ArmRequestFrame),}",
            "pubenumMcuFrame{Telemetry(McuTelemetry),Pong(PongFrame),Hello(HelloFrame),JointTelemetry(JointTelemetry),ParamSnapshot(ParamSnapshot),}"
        )
        .as_bytes();
        let expected_schema_hash = oracle_crc32c_bitwise(CANONICAL_NORMALIZED_SCHEMA);
        assert_eq!(WIRE_SCHEMA_HASH, expected_schema_hash);
        assert_ne!(WIRE_SCHEMA_HASH, 0);
        assert_ne!(WIRE_BUILD_ID, 0);

        assert_eq!(WireDirection::from_byte(0), None);
        assert_eq!(
            WireDirection::from_byte(1),
            Some(WireDirection::CompanionToMcu)
        );
        assert_eq!(
            WireDirection::from_byte(2),
            Some(WireDirection::McuToCompanion)
        );
        assert_eq!(WireDirection::from_byte(3), None);
        assert_eq!(WireDirection::from_byte(u8::MAX), None);

        // 1. CompanionFrame variants + ALL 4 CompanionMode variants (`0..=3`):
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

        // CompanionFrame::Command(0) + CompanionMode::Disarmed(0)
        let cmd_disarmed = CompanionFrame::Command(CompanionCommand {
            seq: 1,
            mcu_session_nonce: 9,
            producer_mcu_us: 2,
            source_age_us: 3,
            mode: CompanionMode::Disarmed,
        });
        let w = encode_companion_frame(&cmd_disarmed, &mut buf).unwrap();
        assert_matches_oracle_wire(
            w,
            WireDirection::CompanionToMcu,
            &[0x00, 0x01, 0x09, 0x02, 0x03, 0x00],
        );
        assert_eq!(decode_companion_frame(w), Ok(cmd_disarmed));

        // CompanionFrame::Command(0) + CompanionMode::TeleopVelocity(1) vs AutonomousVelocity(2)
        // Identical f32 payloads MUST serialize to distinct discriminant bytes (0x01 vs 0x02)!
        let f_1 = 1.0f32.to_le_bytes();
        let f_2 = (-2.0f32).to_le_bytes();
        let f_3 = 0.5f32.to_le_bytes();
        let f_4 = 0.25f32.to_le_bytes();

        let cmd_teleop = CompanionFrame::Command(CompanionCommand {
            seq: 3,
            mcu_session_nonce: 8,
            producer_mcu_us: 5,
            source_age_us: 4,
            mode: CompanionMode::TeleopVelocity {
                vx_m_s: 1.0,
                vy_m_s: -2.0,
                vz_m_s: 0.5,
                yaw_rate_rad_s: 0.25,
            },
        });
        let mut expected_teleop_payload = [0u8; 22];
        expected_teleop_payload[..6].copy_from_slice(&[0x00, 0x03, 0x08, 0x05, 0x04, 0x01]);
        expected_teleop_payload[6..10].copy_from_slice(&f_1);
        expected_teleop_payload[10..14].copy_from_slice(&f_2);
        expected_teleop_payload[14..18].copy_from_slice(&f_3);
        expected_teleop_payload[18..22].copy_from_slice(&f_4);
        let mut teleop_wire_copy = [0u8; MAX_WIRE_FRAME_LEN];
        let teleop_len = {
            let wt = encode_companion_frame(&cmd_teleop, &mut buf).unwrap();
            assert_matches_oracle_wire(wt, WireDirection::CompanionToMcu, &expected_teleop_payload);
            assert_eq!(decode_companion_frame(wt), Ok(cmd_teleop));
            teleop_wire_copy[..wt.len()].copy_from_slice(wt);
            wt.len()
        };

        let cmd_auto = CompanionFrame::Command(CompanionCommand {
            seq: 3,
            mcu_session_nonce: 8,
            producer_mcu_us: 5,
            source_age_us: 4,
            mode: CompanionMode::AutonomousVelocity {
                vx_m_s: 1.0,
                vy_m_s: -2.0,
                vz_m_s: 0.5,
                yaw_rate_rad_s: 0.25,
            },
        });
        let mut expected_auto_payload = expected_teleop_payload;
        expected_auto_payload[5] = 0x02; // AutonomousVelocity discriminant = 2
        let wa = encode_companion_frame(&cmd_auto, &mut buf).unwrap();
        assert_matches_oracle_wire(wa, WireDirection::CompanionToMcu, &expected_auto_payload);
        assert_ne!(wa, &teleop_wire_copy[..teleop_len]);
        assert_eq!(decode_companion_frame(wa), Ok(cmd_auto));

        // CompanionFrame::Command(0) + CompanionMode::HoldPosition(3)
        let cmd_hold = CompanionFrame::Command(CompanionCommand {
            seq: 5,
            mcu_session_nonce: 7,
            producer_mcu_us: 6,
            source_age_us: 7,
            mode: CompanionMode::HoldPosition,
        });
        let wh = encode_companion_frame(&cmd_hold, &mut buf).unwrap();
        assert_matches_oracle_wire(
            wh,
            WireDirection::CompanionToMcu,
            &[0x00, 0x05, 0x07, 0x06, 0x07, 0x03],
        );
        assert_eq!(decode_companion_frame(wh), Ok(cmd_hold));

        // CompanionFrame::Ping(1)
        let c_ping = CompanionFrame::Ping(PingFrame {
            ping_seq: 1,
            t1_companion_tx_us: 2,
        });
        let wp = encode_companion_frame(&c_ping, &mut buf).unwrap();
        assert_matches_oracle_wire(wp, WireDirection::CompanionToMcu, &[0x01, 0x01, 0x02]);
        assert_eq!(decode_companion_frame(wp), Ok(c_ping));

        // CompanionFrame::Hello(2)
        let c_hello = CompanionFrame::Hello(HelloFrame {
            wire_version: 2,
            schema_hash: 3,
            build_id: 4,
            session_nonce: 5,
            last_arm_seq: None,
        });
        let whello = encode_companion_frame(&c_hello, &mut buf).unwrap();
        assert_matches_oracle_wire(
            whello,
            WireDirection::CompanionToMcu,
            &[0x02, 0x02, 0x03, 0x04, 0x05, 0x00],
        );
        assert_eq!(decode_companion_frame(whello), Ok(c_hello));

        // CompanionFrame::ArmRequest(3)
        let c_arm = CompanionFrame::ArmRequest(ArmRequestFrame {
            seq: 1,
            mcu_session_nonce: 2,
            timestamp_us: 3,
            sync_ping_seq: 4,
            sync_t3_mcu_us: 5,
        });
        let warm = encode_companion_frame(&c_arm, &mut buf).unwrap();
        assert_matches_oracle_wire(
            warm,
            WireDirection::CompanionToMcu,
            &[0x03, 0x01, 0x02, 0x03, 0x04, 0x05],
        );
        assert_eq!(decode_companion_frame(warm), Ok(c_arm));

        // 2. McuFrame variants + ALL 5 VehicleDomain variants (`0..=4`) + ALL 4 ControlAuthority variants (`0..=3`):
        let domain_cases = [
            (VehicleDomain::Quadcopter, 0x00u8),
            (VehicleDomain::Rover, 0x01u8),
            (VehicleDomain::SurfaceBoat, 0x02u8),
            (VehicleDomain::Biped, 0x03u8),
            (VehicleDomain::Quadruped, 0x04u8),
        ];
        let auth_cases = [
            (ControlAuthority::DirectCrsfOverride, 0x00u8),
            (ControlAuthority::CompanionTeleop, 0x01u8),
            (ControlAuthority::CompanionAutonomous, 0x02u8),
            (ControlAuthority::McuFailsafe, 0x03u8),
        ];
        for (domain, dom_disc) in domain_cases {
            for (authority, auth_disc) in auth_cases {
                let telem_unavailable = McuFrame::Telemetry(McuTelemetry {
                    uptime_us: 7,
                    domain: Some(domain),
                    param_status: ParamLoadStatus::Loaded,
                    active_authority: authority,
                    armed: true,
                    arm_blockers: 0,
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                    imu: ImuTelemetry::Unavailable,
                    imu_fault_count: 13,
                    loop_dt_us: 8,
                    max_loop_dt_us: 9,
                    failsafe_count: 10,
                    crc_error_count: 11,
                    schema_mismatch_count: 12,
                });
                let mut expected_unavail_payload = [0u8; 31];
                expected_unavail_payload[0] = 0x00; // McuFrame::Telemetry discriminant = 0
                expected_unavail_payload[1] = 0x07; // uptime_us = 7
                expected_unavail_payload[2] = 0x01; // Option::Some
                expected_unavail_payload[3] = dom_disc;
                expected_unavail_payload[4] = 0x00; // ParamLoadStatus::Loaded
                expected_unavail_payload[5] = auth_disc;
                expected_unavail_payload[6] = 0x01; // armed = true
                expected_unavail_payload[7] = 0x00; // arm_blockers = 0
                expected_unavail_payload[8..12].copy_from_slice(&1.0f32.to_le_bytes()); // quat[0] = 1.0, rest 0.0
                expected_unavail_payload[24] = 0x00; // ImuTelemetry::Unavailable discriminant = 0
                expected_unavail_payload[25] = 0x0D; // imu_fault_count = 13
                expected_unavail_payload[26] = 0x08; // loop_dt_us = 8
                expected_unavail_payload[27] = 0x09; // max_loop_dt_us = 9
                expected_unavail_payload[28] = 0x0A; // failsafe_count = 10
                expected_unavail_payload[29] = 0x0B; // crc_error_count = 11
                expected_unavail_payload[30] = 0x0C; // schema_mismatch_count = 12

                let wu = encode_mcu_frame(&telem_unavailable, &mut buf).unwrap();
                assert_matches_oracle_wire(
                    wu,
                    WireDirection::McuToCompanion,
                    &expected_unavail_payload,
                );
                assert_eq!(decode_mcu_frame(wu), Ok(telem_unavailable));

                let telem_sample = McuFrame::Telemetry(McuTelemetry {
                    uptime_us: 7,
                    domain: Some(domain),
                    param_status: ParamLoadStatus::Loaded,
                    active_authority: authority,
                    armed: true,
                    arm_blockers: 0,
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                    imu: ImuTelemetry::Sample {
                        sample_mcu_us: 6,
                        latest_read_ok: true,
                        body_rates_rad_s: [0.0, 0.0, 0.0],
                        accel_body_m_s2: [0.0, 0.0, 0.0],
                        temp_c: 25.0,
                    },
                    imu_fault_count: 13,
                    loop_dt_us: 8,
                    max_loop_dt_us: 9,
                    failsafe_count: 10,
                    crc_error_count: 11,
                    schema_mismatch_count: 12,
                });
                let mut expected_sample_payload = [0u8; 61];
                expected_sample_payload[0] = 0x00; // McuFrame::Telemetry discriminant = 0
                expected_sample_payload[1] = 0x07; // uptime_us = 7
                expected_sample_payload[2] = 0x01; // Option::Some
                expected_sample_payload[3] = dom_disc;
                expected_sample_payload[4] = 0x00; // ParamLoadStatus::Loaded
                expected_sample_payload[5] = auth_disc;
                expected_sample_payload[6] = 0x01; // armed = true
                expected_sample_payload[7] = 0x00; // arm_blockers = 0
                expected_sample_payload[8..12].copy_from_slice(&1.0f32.to_le_bytes()); // quat[0] = 1.0, rest 0.0
                expected_sample_payload[24] = 0x01; // ImuTelemetry::Sample discriminant = 1
                expected_sample_payload[25] = 0x06; // sample_mcu_us = 6
                expected_sample_payload[26] = 0x01; // latest_read_ok = true
                expected_sample_payload[51..55].copy_from_slice(&25.0f32.to_le_bytes()); // temp_c = 25.0
                expected_sample_payload[55] = 0x0D; // imu_fault_count = 13
                expected_sample_payload[56] = 0x08; // loop_dt_us = 8
                expected_sample_payload[57] = 0x09; // max_loop_dt_us = 9
                expected_sample_payload[58] = 0x0A; // failsafe_count = 10
                expected_sample_payload[59] = 0x0B; // crc_error_count = 11
                expected_sample_payload[60] = 0x0C; // schema_mismatch_count = 12

                let ws = encode_mcu_frame(&telem_sample, &mut buf).unwrap();
                assert_matches_oracle_wire(
                    ws,
                    WireDirection::McuToCompanion,
                    &expected_sample_payload,
                );
                assert_eq!(decode_mcu_frame(ws), Ok(telem_sample));
            }
        }

        // McuFrame::Pong(1)
        let m_pong = McuFrame::Pong(PongFrame {
            ping_seq: 1,
            t1_companion_tx_us: 2,
            t2_mcu_rx_us: 3,
            t3_mcu_tx_us: 4,
        });
        let wpong = encode_mcu_frame(&m_pong, &mut buf).unwrap();
        assert_matches_oracle_wire(
            wpong,
            WireDirection::McuToCompanion,
            &[0x01, 0x01, 0x02, 0x03, 0x04],
        );
        assert_eq!(decode_mcu_frame(wpong), Ok(m_pong));

        // McuFrame::Hello(2) with last_arm_seq = None and Some(16)
        let m_hello = McuFrame::Hello(HelloFrame {
            wire_version: 2,
            schema_hash: 3,
            build_id: 4,
            session_nonce: 6,
            last_arm_seq: None,
        });
        let wmhello = encode_mcu_frame(&m_hello, &mut buf).unwrap();
        assert_matches_oracle_wire(
            wmhello,
            WireDirection::McuToCompanion,
            &[0x02, 0x02, 0x03, 0x04, 0x06, 0x00],
        );
        assert_eq!(decode_mcu_frame(wmhello), Ok(m_hello));

        let m_hello_arm = McuFrame::Hello(HelloFrame {
            wire_version: 2,
            schema_hash: 3,
            build_id: 4,
            session_nonce: 6,
            last_arm_seq: Some(16),
        });
        let wmhello_arm = encode_mcu_frame(&m_hello_arm, &mut buf).unwrap();
        assert_matches_oracle_wire(
            wmhello_arm,
            WireDirection::McuToCompanion,
            &[0x02, 0x02, 0x03, 0x04, 0x06, 0x01, 0x10],
        );
        assert_eq!(decode_mcu_frame(wmhello_arm), Ok(m_hello_arm));
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn aligned_max_payload_244_bytes_encodes_and_passes_pre_deserialize_boundary_within_256b() {
        // Both all-0x00 and all-0xFF 244-byte payloads (`254` unstuffed bytes) must encode within
        // `MAX_WIRE_FRAME_LEN` (`256` bytes) and pass COBS + CRC-32C + header validation (failing
        // only at postcard deserialization of the synthetic 244-byte payload, NEVER `FrameOverflow`!).
        for fill in [0x00u8, 0xFFu8] {
            let mut raw = [fill; MAX_RAW_PAYLOAD_LEN];
            raw[0] = 0x7F; // invalid postcard enum discriminant so we prove pre-deserialize header passed!
            let mut out = [0u8; MAX_WIRE_FRAME_LEN];
            let wire = encode_raw_payload_with_header(
                WIRE_PROTOCOL_VERSION,
                WireDirection::CompanionToMcu.as_byte(),
                WIRE_SCHEMA_HASH,
                &raw,
                &mut out,
            )
            .expect("244-byte max payload must encode into 256-byte wire buffer");
            assert_eq!(wire.len(), MAX_WIRE_FRAME_LEN);
            assert_eq!(wire.last(), Some(&0x00));
            assert!(!wire[..wire.len() - 1].contains(&0x00));

            // Exact output buffer size check (`wire.len() - 1` fails, `wire.len()` succeeds):
            let mut one_short = [0u8; MAX_WIRE_FRAME_LEN - 1];
            assert_eq!(
                encode_raw_payload_with_header(
                    WIRE_PROTOCOL_VERSION,
                    WireDirection::CompanionToMcu.as_byte(),
                    WIRE_SCHEMA_HASH,
                    &raw,
                    &mut one_short,
                ),
                Err(EncodeError::OutputBufferTooSmall)
            );

            // Both single-frame and streaming decoder accept the full 255-byte COBS body + `0x00`:
            assert_eq!(
                decode_companion_frame(wire),
                Err(DecodeError::IntegrityOrDeserializeFailure)
            );
            let mut stream = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::default();
            let mut outcome = None;
            for &b in wire {
                if let Some(res) = stream.push_byte(b) {
                    outcome = Some(res);
                }
            }
            assert_eq!(
                outcome,
                Some(Err(DecodeError::IntegrityOrDeserializeFailure))
            );
        }

        // 245-byte payload (`MAX_RAW_PAYLOAD_LEN + 1`) is rejected by encoder as `PayloadTooLarge`:
        let too_big = [0x11u8; MAX_RAW_PAYLOAD_LEN + 1];
        let mut out = [0u8; MAX_WIRE_FRAME_LEN + 8];
        assert_eq!(
            encode_raw_payload_with_header(
                WIRE_PROTOCOL_VERSION,
                WireDirection::CompanionToMcu.as_byte(),
                WIRE_SCHEMA_HASH,
                &too_big,
                &mut out,
            ),
            Err(EncodeError::PayloadTooLarge)
        );

        // Short unstuffed frame (< 10 bytes: cannot hold 6-byte header + 4-byte CRC-32C) is rejected cleanly:
        let mut short_cobs = [0u8; 16];
        let n = cobs::encode(&[0x02, 0x01, 0xAA, 0xBB, 0xCC], &mut short_cobs);
        short_cobs[n] = 0x00;
        assert_eq!(
            decode_companion_frame(&short_cobs[..=n]),
            Err(DecodeError::IntegrityOrDeserializeFailure)
        );
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn every_single_bit_flip_in_encoded_frame_is_rejected_as_integrity_or_cobs_error() {
        let frame = sample_mcu_frames()[0];
        let mut orig_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let orig_len = encode_mcu_frame(&frame, &mut orig_buf)
            .expect("encode")
            .len();

        for byte_idx in 0..(orig_len - 1) {
            for bit in 0..8u8 {
                let mut mutated = [0u8; MAX_WIRE_FRAME_LEN];
                mutated[..orig_len].copy_from_slice(&orig_buf[..orig_len]);
                mutated[byte_idx] ^= 1u8 << bit;

                let err = if mutated[byte_idx] == 0x00 {
                    decode_mcu_frame(&mutated[..=byte_idx]).expect_err("truncated frame must fail")
                } else {
                    decode_mcu_frame(&mutated[..orig_len])
                        .expect_err("bit-flipped frame must fail CRC-32C or COBS")
                };
                assert!(
                    !err.is_protocol_mismatch(),
                    "corrupted wire byte {byte_idx} bit {bit} yielded {err:?} instead of CRC/COBS error"
                );
            }
        }
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    #[test]
    fn version_schema_and_direction_mismatches_fail_before_postcard_deserialization() {
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

        // Use an unparseable future postcard enum discriminant `0x7F` in payload: if `postcard`
        // ran before header checks, all three cases below would return `IntegrityOrDeserializeFailure`!
        let future_payload = [0x7Fu8, 0xDE, 0xAD, 0xBE, 0xEF];

        // 1. Unsupported protocol version -> `UnsupportedVersion` (`is_protocol_mismatch() == true`)
        let bad_ver = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION + 1,
            WireDirection::CompanionToMcu.as_byte(),
            WIRE_SCHEMA_HASH,
            &future_payload,
            &mut buf,
        )
        .unwrap();
        let ver_err = decode_companion_frame(bad_ver).unwrap_err();
        assert_eq!(
            ver_err,
            DecodeError::UnsupportedVersion(WIRE_PROTOCOL_VERSION + 1)
        );
        assert!(ver_err.is_protocol_mismatch());

        // 2. Unbumped protocol version + altered schema hash -> `SchemaMismatch` (`is_protocol_mismatch() == true`)
        let alt_hash = WIRE_SCHEMA_HASH ^ 0x0102_0304;
        let bad_schema = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION,
            WireDirection::CompanionToMcu.as_byte(),
            alt_hash,
            &future_payload,
            &mut buf,
        )
        .unwrap();
        let schema_err = decode_companion_frame(bad_schema).unwrap_err();
        assert_eq!(
            schema_err,
            DecodeError::SchemaMismatch {
                expected: WIRE_SCHEMA_HASH,
                got: alt_hash,
            }
        );
        assert!(schema_err.is_protocol_mismatch());

        // 3. Echoed opposite-direction frames -> `WrongDirection` (`is_protocol_mismatch() == true`)
        let mcu_pong = encode_mcu_frame(&sample_mcu_frames()[1], &mut buf).unwrap();
        let dir_err_mcu = decode_companion_frame(mcu_pong).unwrap_err();
        assert_eq!(
            dir_err_mcu,
            DecodeError::WrongDirection {
                expected: WireDirection::CompanionToMcu,
                got: WireDirection::McuToCompanion.as_byte(),
            }
        );
        assert!(dir_err_mcu.is_protocol_mismatch());

        let comp_ping = encode_companion_frame(&sample_companion_frames()[1], &mut buf).unwrap();
        let dir_err_comp = decode_mcu_frame(comp_ping).unwrap_err();
        assert_eq!(
            dir_err_comp,
            DecodeError::WrongDirection {
                expected: WireDirection::McuToCompanion,
                got: WireDirection::CompanionToMcu.as_byte(),
            }
        );
        assert!(dir_err_comp.is_protocol_mismatch());

        // 4. Legacy Wire v2..=v6 frames fail closed at byte 0 with `UnsupportedVersion(2..=6)`
        //    (`is_protocol_mismatch() == true`) in both directions, while upgraded Wire v7
        //    (`WIRE_PROTOCOL_VERSION == 7`) peers interoperate cleanly.
        assert_eq!(WIRE_PROTOCOL_VERSION, 8);
        assert_ne!(WIRE_SCHEMA_HASH, 0xa64a_ee57);
        assert_ne!(WIRE_SCHEMA_HASH, 0x0181_faa8);
        assert_ne!(WIRE_SCHEMA_HASH, 0x1895_2364);
        assert_ne!(WIRE_SCHEMA_HASH, 0xc61c_8db9);
        for (legacy_ver, legacy_hash) in [
            (2u8, 0xa64a_ee57u32),
            (3u8, 0x0181_faa8u32),
            (4u8, 0x1895_2364u32),
            (5u8, 0xc61c_8db9u32),
            (6u8, 0x1122_3344u32),
        ] {
            let legacy_comp_ping = encode_raw_payload_with_header(
                legacy_ver,
                WireDirection::CompanionToMcu.as_byte(),
                legacy_hash,
                &[0x01, 0x2A, 0xA0, 0x8D, 0x06],
                &mut buf,
            )
            .unwrap();
            let comp_err = decode_companion_frame(legacy_comp_ping).unwrap_err();
            assert_eq!(comp_err, DecodeError::UnsupportedVersion(legacy_ver));
            assert!(comp_err.is_protocol_mismatch());

            let legacy_mcu_pong = encode_raw_payload_with_header(
                legacy_ver,
                WireDirection::McuToCompanion.as_byte(),
                legacy_hash,
                &[0x01, 0x2A, 0xC4, 0x8D, 0x06, 0xCE, 0x8D, 0x06],
                &mut buf,
            )
            .unwrap();
            let mcu_err = decode_mcu_frame(legacy_mcu_pong).unwrap_err();
            assert_eq!(mcu_err, DecodeError::UnsupportedVersion(legacy_ver));
            assert!(mcu_err.is_protocol_mismatch());
        }

        assert!(!DecodeError::EmptyFrame.is_protocol_mismatch());
        assert!(!DecodeError::FrameOverflow.is_protocol_mismatch());
        assert!(!DecodeError::CobsFailure.is_protocol_mismatch());
        assert!(!DecodeError::IntegrityOrDeserializeFailure.is_protocol_mismatch());
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Pure `#![no_std]` MCU wire trunk endpoint state machine
    #[test]
    fn seq_is_newer_enforces_exact_half_ring_serial_arithmetic() {
        assert!(!seq_is_newer(0, 0));
        assert!(!seq_is_newer(42, 42));
        assert!(seq_is_newer(43, 42));
        assert!(seq_is_newer(42u32.wrapping_add(0x7FFF_FFFF), 42));
        assert!(!seq_is_newer(42u32.wrapping_add(0x8000_0000), 42));
        assert!(!seq_is_newer(41, 42));
        assert!(seq_is_newer(0, u32::MAX));
        assert!(seq_is_newer(5, u32::MAX - 2));
        assert!(!seq_is_newer(u32::MAX, 0));
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Self-healing byte-stream resynchronization
    #[test]
    fn streaming_decoders_recover_after_truncation_corruption_overflow_and_reset() {
        let frames = sample_companion_frames();
        let mut stream = [0u8; 1024];
        let mut cursor = 0usize;

        stream[cursor] = 0x00;
        cursor += 1;

        cursor += encode_companion_frame(&frames[0], &mut stream[cursor..])
            .unwrap()
            .len();

        let mut scratch = [0u8; MAX_WIRE_FRAME_LEN];
        let f1_wire = encode_companion_frame(&frames[1], &mut scratch).unwrap();
        let half = f1_wire.len() / 2;
        stream[cursor..cursor + half].copy_from_slice(&f1_wire[..half]);
        cursor += half;
        stream[cursor] = 0x00;
        cursor += 1;

        cursor += encode_companion_frame(&frames[1], &mut stream[cursor..])
            .unwrap()
            .len();

        let bad_len = encode_companion_frame(&frames[2], &mut stream[cursor..])
            .unwrap()
            .len();
        stream[cursor + 2] ^= 0x04;
        if stream[cursor + 2] == 0x00 {
            stream[cursor + 2] = 0x7F;
        }
        cursor += bad_len;

        cursor += encode_companion_frame(&frames[2], &mut stream[cursor..])
            .unwrap()
            .len();

        for chunk_size in [1usize, 3, 7, 19, cursor] {
            let mut decoder = CompanionFrameDecoder::<MAX_COBS_BODY_LEN>::new();
            let mut ok_frames = [None; 3];
            let mut ok_count = 0usize;
            let mut err_count = 0usize;

            for chunk in stream[..cursor].chunks(chunk_size) {
                for &b in chunk {
                    if let Some(res) = decoder.push_byte(b) {
                        match res {
                            Ok(f) => {
                                ok_frames[ok_count] = Some(f);
                                ok_count += 1;
                            }
                            Err(_) => {
                                err_count += 1;
                            }
                        }
                    }
                }
            }
            assert_eq!(err_count, 3);
            assert_eq!(ok_count, 3);
            assert_eq!(
                ok_frames,
                [Some(frames[0]), Some(frames[1]), Some(frames[2])]
            );
        }

        // Sticky overflow + manual reset() coverage on both CompanionFrameDecoder and McuFrameDecoder:
        let mut comp_small = CompanionFrameDecoder::<64>::new();
        for _ in 0..64 {
            assert_eq!(comp_small.push_byte(0x55), None);
        }
        // 65th byte (`len == 64 >= 64`) triggers sticky overflow; `reset()` mid-overflow clears both `len` and `overflowed`:
        assert_eq!(comp_small.push_byte(0x55), None);
        comp_small.reset();
        let mut ping_wire = [0u8; 64];
        let encoded_ping = encode_companion_frame(&frames[1], &mut ping_wire).unwrap();
        let mut after_reset = None;
        for &b in encoded_ping {
            if let Some(res) = comp_small.push_byte(b) {
                after_reset = Some(res);
            }
        }
        assert_eq!(after_reset, Some(Ok(frames[1])));

        let mut mcu_small = McuFrameDecoder::<64>::default();
        for _ in 0..100 {
            assert_eq!(mcu_small.push_byte(0x55), None);
        }
        assert_eq!(
            mcu_small.push_byte(0x00),
            Some(Err(DecodeError::FrameOverflow))
        );
        let mcu_frames = sample_mcu_frames();
        let mut pong_wire = [0u8; 64];
        let encoded_pong = encode_mcu_frame(&mcu_frames[1], &mut pong_wire).unwrap();
        let mut recovered_pong = None;
        for &b in encoded_pong {
            if let Some(res) = mcu_small.push_byte(b) {
                recovered_pong = Some(res);
            }
        }
        assert_eq!(recovered_pong, Some(Ok(mcu_frames[1])));

        // Explicit `McuFrameDecoder::reset()` clears partial non-delimiter bytes cleanly:
        assert_eq!(mcu_small.push_byte(encoded_pong[0]), None);
        mcu_small.reset();
        let mut after_mcu_reset = None;
        for &b in encoded_pong {
            if let Some(res) = mcu_small.push_byte(b) {
                after_mcu_reset = Some(res);
            }
        }
        assert_eq!(after_mcu_reset, Some(Ok(mcu_frames[1])));
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: COBS-delimited CRC32 wire framing
    // spec: openspec/specs/wire-link/spec.md#Requirement: Self-healing byte-stream resynchronization
    #[test]
    fn decoder_rejects_joined_frames_oversized_single_slice_and_surplus_payload_bytes() {
        let ping = sample_companion_frames()[1];
        let mut f1_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let f1 = encode_companion_frame(&ping, &mut f1_buf).unwrap();

        // 1. Joined frames with interior 0x00 fail with CobsFailure:
        let mut joined = [0u8; MAX_WIRE_FRAME_LEN];
        joined[..f1.len()].copy_from_slice(f1);
        joined[f1.len()..2 * f1.len()].copy_from_slice(f1);
        assert_eq!(
            decode_companion_frame(&joined[..2 * f1.len()]),
            Err(DecodeError::CobsFailure)
        );

        // 2. Empty and single-delimiter slices fail with EmptyFrame:
        assert_eq!(decode_companion_frame(&[]), Err(DecodeError::EmptyFrame));
        assert_eq!(
            decode_companion_frame(&[0x00]),
            Err(DecodeError::EmptyFrame)
        );

        // 3. Direct slice with 256 non-zero COBS bytes (> MAX_COBS_BODY_LEN = 255) fails with FrameOverflow:
        let oversized = [0x33u8; MAX_COBS_BODY_LEN + 1];
        assert_eq!(
            decode_companion_frame(&oversized),
            Err(DecodeError::FrameOverflow)
        );

        // 4. Valid CRC-32C + valid header + valid Ping postcard payload + 2 surplus trailing bytes -> IntegrityOrDeserializeFailure!
        let mut surplus_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let surplus_wire = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION,
            WireDirection::CompanionToMcu.as_byte(),
            WIRE_SCHEMA_HASH,
            &[0x01, 0x07, 0x09, 0xDE, 0xAD],
            &mut surplus_buf,
        )
        .unwrap();
        assert_eq!(
            decode_companion_frame(surplus_wire),
            Err(DecodeError::IntegrityOrDeserializeFailure)
        );
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn clock_sync_converges_within_50us_at_multi_hour_timestamps_without_float_loss() {
        let true_offset_us: i64 = 1_234_567_891;
        let base_companion_us: u64 = 36_000_000_000;
        let mut sync = ClockSync::new(5_000, 500);

        let fwd_delays_us: [u64; 16] = [
            220, 185, 210, 195, 205, 190, 215, 180, 200, 212, 188, 204, 196, 208, 192, 200,
        ];
        let rev_delays_us: [u64; 16] = [
            180, 205, 190, 200, 185, 210, 195, 205, 196, 188, 208, 192, 204, 190, 206, 198,
        ];

        for i in 0..16 {
            let t1 = base_companion_us + (i as u64) * 20_000;
            let t2 =
                ((t1 as i128) + i128::from(true_offset_us) + i128::from(fwd_delays_us[i])) as u64;
            let t3 = t2 + 35;
            let t4 =
                ((t3 as i128) - i128::from(true_offset_us) + i128::from(rev_delays_us[i])) as u64;

            let sample = sync.observe(t1, t2, t3, t4).expect("valid sample");
            assert_eq!(sample.rtt_us, fwd_delays_us[i] + rev_delays_us[i]);
            assert!((sample.offset_us - true_offset_us).abs() <= 50);
        }

        assert!(sync.is_locked());
        assert_eq!(sync.valid_samples(), 16);
        assert_eq!(sync.rejected_samples(), 0);

        let query_companion_us = base_companion_us + 500_000 + 17;
        let expected_mcu_us =
            (query_companion_us as i128 + i128::from(sync.offset_us().unwrap())) as u64;
        assert_eq!(
            sync.companion_to_mcu_us(query_companion_us),
            Some(expected_mcu_us)
        );
        assert_eq!(
            sync.companion_to_mcu_us(query_companion_us + 1),
            Some(expected_mcu_us + 1)
        );
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn clock_sync_rejects_high_rtt_and_non_monotonic_spikes_and_clamps_slew() {
        let mut sync = ClockSync::new(5_000, 500);
        assert_eq!(sync.companion_to_mcu_us(1_000_000), None);

        let first = sync.observe(10_000, 50_200, 50_250, 10_450).unwrap();
        assert_eq!(first.offset_us, 40_000);
        assert_eq!(first.rtt_us, 400);

        assert_eq!(
            sync.observe(20_000, 65_000, 65_010, 25_011),
            Err(ClockSyncReject::RttTooHigh {
                rtt_us: 5_001,
                max_rtt_us: 5_000,
            })
        );
        assert_eq!(sync.offset_us(), Some(40_000));

        assert_eq!(
            sync.observe(30_000, 70_200, 70_250, 29_999),
            Err(ClockSyncReject::NonMonotonicTimestamps)
        );
        assert_eq!(
            sync.observe(30_000, 70_250, 70_200, 30_450),
            Err(ClockSyncReject::NonMonotonicTimestamps)
        );
        assert_eq!(
            sync.observe(30_000, 70_200, 70_800, 30_450),
            Err(ClockSyncReject::NonMonotonicTimestamps)
        );
        assert_eq!(sync.offset_us(), Some(40_000));
        assert_eq!(sync.rejected_samples(), 4);

        let slewed_up = sync.observe(40_000, 82_200, 82_250, 40_450).unwrap();
        assert_eq!(slewed_up.offset_us, 40_500);

        let slewed_down = sync.observe(50_000, 88_700, 88_750, 50_450).unwrap();
        assert_eq!(slewed_down.offset_us, 40_000);
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn clock_sync_enforces_100us_asymmetry_boundary_and_counts_offset_overflow_rejections() {
        let true_offset_us: i64 = 250_000;
        let t1: u64 = 1_000_000;

        let mut sync_pos = ClockSync::new(5_000, 500);
        let t2_pos = (i128::from(t1) + i128::from(true_offset_us) + 250) as u64;
        let t3_pos = t2_pos + 40;
        let t4_pos = (i128::from(t3_pos) - i128::from(true_offset_us) + 150) as u64;
        let sample_pos = sync_pos.observe(t1, t2_pos, t3_pos, t4_pos).unwrap();
        assert_eq!(sample_pos.rtt_us, 400);
        assert_eq!(sample_pos.offset_us - true_offset_us, 50);

        let mut sync_neg = ClockSync::new(5_000, 500);
        let t2_neg = (i128::from(t1) + i128::from(true_offset_us) + 150) as u64;
        let t3_neg = t2_neg + 40;
        let t4_neg = (i128::from(t3_neg) - i128::from(true_offset_us) + 250) as u64;
        let sample_neg = sync_neg.observe(t1, t2_neg, t3_neg, t4_neg).unwrap();
        assert_eq!(sample_neg.rtt_us, 400);
        assert_eq!(sample_neg.offset_us - true_offset_us, -50);

        assert_eq!(
            sync_pos.observe(0, u64::MAX, u64::MAX, 0),
            Err(ClockSyncReject::OffsetOverflow)
        );
        assert_eq!(sync_pos.offset_us(), Some(true_offset_us + 50));
        assert_eq!(sync_pos.last_rtt_us(), Some(400));
        assert_eq!(sync_pos.valid_samples(), 1);
        assert_eq!(sync_pos.rejected_samples(), 1);
    }

    // spec: openspec/specs/wire-link/spec.md#Requirement: MCU health and watchdog telemetry diagnostics
    #[test]
    fn mcu_telemetry_watchdog_and_schema_mismatch_diagnostics_round_trip() {
        let worst_case_telem = McuTelemetry {
            uptime_us: u64::MAX,
            domain: Some(VehicleDomain::Quadcopter),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: ARM_BLOCKER_KNOWN_MASK,
            quat_wxyz: [0.5, -0.5, 0.5, -0.5],
            imu: ImuTelemetry::Sample {
                sample_mcu_us: u64::MAX - 4_000,
                latest_read_ok: false,
                body_rates_rad_s: [-3.5, 2.25, 1.125],
                accel_body_m_s2: [0.25, -0.75, -9.806_65],
                temp_c: 42.5,
            },
            imu_fault_count: u32::MAX - 3,
            loop_dt_us: 1_000,
            max_loop_dt_us: u16::MAX,
            failsafe_count: u32::MAX - 2,
            crc_error_count: u32::MAX - 1,
            schema_mismatch_count: u32::MAX,
        };
        let frame = McuFrame::Telemetry(worst_case_telem);

        let mut buf = [0xFFu8; MAX_WIRE_FRAME_LEN];
        let wire = encode_mcu_frame(&frame, &mut buf).expect("worst-case McuTelemetry must encode");
        assert!(wire.len() <= 128);
        assert_eq!(wire.last(), Some(&0x00));
        assert!(!wire[..wire.len() - 1].contains(&0x00));

        let decoded = decode_mcu_frame(wire).expect("decode worst-case McuTelemetry");
        assert_eq!(decoded, frame);
        match decoded {
            McuFrame::Telemetry(t) => {
                assert_eq!(t.imu_fault_count, u32::MAX - 3);
                assert_eq!(t.loop_dt_us, 1_000);
                assert_eq!(t.max_loop_dt_us, u16::MAX);
                assert_eq!(t.failsafe_count, u32::MAX - 2);
                assert_eq!(t.crc_error_count, u32::MAX - 1);
                assert_eq!(t.schema_mismatch_count, u32::MAX);
            }
            other => panic!("unexpected frame variant: {other:?}"),
        }
        assert_eq!(
            WIRE_SCHEMA_HASH,
            env!("BBWIRE_SCHEMA_HASH_DEC").parse::<u32>().unwrap()
        );
        assert_eq!(
            WIRE_BUILD_ID,
            env!("BBWIRE_BUILD_ID_DEC").parse::<u64>().unwrap()
        );
        assert_eq!(parse_u64_dec("18446744073709551615"), u64::MAX);
    }

    // spec: wire-link / Explicit IMU measurement availability, sample age, and fault count in McuTelemetry
    #[test]
    fn imu_telemetry_freshness_and_finiteness_boundaries() {
        let base = McuTelemetry {
            uptime_us: 100_000,
            domain: Some(VehicleDomain::Quadcopter),
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1_000,
            max_loop_dt_us: 1_000,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        assert!(!base.imu.is_finite_sample());
        assert_eq!(base.fresh_body_rates(50_000), None);

        let rates = [0.125, -0.25, 0.5];
        let at_exact_cutoff = McuTelemetry {
            imu: ImuTelemetry::Sample {
                sample_mcu_us: 50_000,
                latest_read_ok: false,
                body_rates_rad_s: rates,
                accel_body_m_s2: [0.0, 0.0, -9.806_65],
                temp_c: 28.0,
            },
            ..base
        };
        assert!(at_exact_cutoff.imu.is_finite_sample());
        assert_eq!(
            at_exact_cutoff.fresh_body_rates(50_000),
            Some((50_000, rates))
        );

        let one_us_stale = McuTelemetry {
            imu: ImuTelemetry::Sample {
                sample_mcu_us: 49_999,
                latest_read_ok: false,
                body_rates_rad_s: rates,
                accel_body_m_s2: [0.0, 0.0, -9.806_65],
                temp_c: 28.0,
            },
            ..base
        };
        assert_eq!(one_us_stale.fresh_body_rates(50_000), None);

        let future_sample = McuTelemetry {
            imu: ImuTelemetry::Sample {
                sample_mcu_us: 100_001,
                latest_read_ok: true,
                body_rates_rad_s: rates,
                accel_body_m_s2: [0.0, 0.0, -9.806_65],
                temp_c: 28.0,
            },
            ..base
        };
        assert_eq!(future_sample.fresh_body_rates(50_000), None);

        for axis in 0..3 {
            let mut bad_gyro = rates;
            bad_gyro[axis] = f32::NAN;
            let bad_g = McuTelemetry {
                imu: ImuTelemetry::Sample {
                    sample_mcu_us: 100_000,
                    latest_read_ok: true,
                    body_rates_rad_s: bad_gyro,
                    accel_body_m_s2: [0.0, 0.0, -9.806_65],
                    temp_c: 28.0,
                },
                ..base
            };
            assert!(!bad_g.imu.is_finite_sample());
            assert_eq!(bad_g.fresh_body_rates(50_000), None);

            let mut bad_accel = [0.0, 0.0, -9.806_65];
            bad_accel[axis] = f32::INFINITY;
            let bad_a = McuTelemetry {
                imu: ImuTelemetry::Sample {
                    sample_mcu_us: 100_000,
                    latest_read_ok: true,
                    body_rates_rad_s: rates,
                    accel_body_m_s2: bad_accel,
                    temp_c: 28.0,
                },
                ..base
            };
            assert!(!bad_a.imu.is_finite_sample());
            assert_eq!(bad_a.fresh_body_rates(50_000), None);
        }

        let bad_temp = McuTelemetry {
            imu: ImuTelemetry::Sample {
                sample_mcu_us: 100_000,
                latest_read_ok: true,
                body_rates_rad_s: rates,
                accel_body_m_s2: [0.0, 0.0, -9.806_65],
                temp_c: f32::NEG_INFINITY,
            },
            ..base
        };
        assert!(!bad_temp.imu.is_finite_sample());
        assert_eq!(bad_temp.fresh_body_rates(50_000), None);
    }

    // spec: wire-link / Boot parameter load status and explicit unknown vehicle domain in McuTelemetry (Wire v4)
    #[test]
    fn param_load_status_and_unknown_domain_round_trip_and_v3_rejected() {
        assert_eq!(WIRE_PROTOCOL_VERSION, 8);
        assert_ne!(WIRE_SCHEMA_HASH, 0x1895_2364);
        assert_ne!(WIRE_SCHEMA_HASH, 0xc61c_8db9);
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

        // Loaded states carry Some(domain) and discriminant 0x00 for ParamLoadStatus::Loaded.
        for (domain, dom_disc) in [
            (VehicleDomain::Quadcopter, 0x00u8),
            (VehicleDomain::Rover, 0x01u8),
            (VehicleDomain::SurfaceBoat, 0x02u8),
        ] {
            let frame = McuFrame::Telemetry(McuTelemetry {
                uptime_us: 42,
                domain: Some(domain),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::McuFailsafe,
                armed: false,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1,
                max_loop_dt_us: 2,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            });
            let mut expected = [0u8; 31];
            expected[0] = 0x00;
            expected[1] = 42;
            expected[2] = 0x01; // Some
            expected[3] = dom_disc;
            expected[4] = 0x00; // ParamLoadStatus::Loaded
            expected[5] = 0x03; // McuFailsafe
            expected[6] = 0x00; // disarmed
            expected[7] = 0x00; // arm_blockers = 0
            expected[8..12].copy_from_slice(&1.0f32.to_le_bytes());
            expected[24] = 0x00; // ImuTelemetry::Unavailable
            expected[26] = 0x01; // loop_dt_us
            expected[27] = 0x02; // max_loop_dt_us

            let wire = encode_mcu_frame(&frame, &mut buf).unwrap();
            assert!(wire.len() <= MAX_WIRE_FRAME_LEN);
            assert!(!wire[..wire.len() - 1].contains(&0x00));
            assert_matches_oracle_wire(wire, WireDirection::McuToCompanion, &expected);
            assert_eq!(decode_mcu_frame(wire), Ok(frame));
        }

        // Every failure state carries domain: None (0x00) and a distinct ParamLoadStatus discriminant (1..=3).
        let failure_cases = [
            (ParamLoadStatus::UnsupportedNewerVersion, 0x01u8),
            (ParamLoadStatus::CorruptUnrecovered, 0x02u8),
            (ParamLoadStatus::FlashReadFailed, 0x03u8),
        ];
        for (status, status_disc) in failure_cases {
            let frame = McuFrame::Telemetry(McuTelemetry {
                uptime_us: 42,
                domain: None,
                param_status: status,
                active_authority: ControlAuthority::McuFailsafe,
                armed: false,
                arm_blockers: 0,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1,
                max_loop_dt_us: 2,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            });
            let mut expected = [0u8; 30];
            expected[0] = 0x00;
            expected[1] = 42;
            expected[2] = 0x00; // Option::None
            expected[3] = status_disc;
            expected[4] = 0x03; // McuFailsafe
            expected[5] = 0x00; // disarmed
            expected[6] = 0x00; // arm_blockers = 0
            expected[7..11].copy_from_slice(&1.0f32.to_le_bytes());
            expected[23] = 0x00; // ImuTelemetry::Unavailable
            expected[25] = 0x01; // loop_dt_us
            expected[26] = 0x02; // max_loop_dt_us

            let wire = encode_mcu_frame(&frame, &mut buf).unwrap();
            assert!(wire.len() <= MAX_WIRE_FRAME_LEN);
            assert!(!wire[..wire.len() - 1].contains(&0x00));
            assert_matches_oracle_wire(wire, WireDirection::McuToCompanion, &expected);
            assert_eq!(decode_mcu_frame(wire), Ok(frame));
        }

        // Wire v3, v4, and v5 frames (even with valid CRC-32C) fail pre-deserialize as UnsupportedVersion.
        for (legacy_ver, legacy_hash) in [
            (3u8, 0x0181_faa8u32),
            (4u8, 0x1895_2364u32),
            (5u8, 0xc61c_8db9u32),
        ] {
            let legacy_wire = encode_raw_payload_with_header(
                legacy_ver,
                WireDirection::McuToCompanion.as_byte(),
                legacy_hash,
                &[0x00, 0x01],
                &mut buf,
            )
            .unwrap();
            assert_eq!(
                decode_mcu_frame(legacy_wire),
                Err(DecodeError::UnsupportedVersion(legacy_ver))
            );
        }

        // Inconsistent (domain, param_status) pairs are rejected by typed encode, typed decode,
        // and streaming McuFrameDecoder (CRC-valid Wire v8 raw payloads).
        let base_telem = McuTelemetry {
            uptime_us: 42,
            domain: None,
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
            arm_blockers: 0,
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            imu: ImuTelemetry::Unavailable,
            imu_fault_count: 0,
            loop_dt_us: 1,
            max_loop_dt_us: 2,
            failsafe_count: 0,
            crc_error_count: 0,
            schema_mismatch_count: 0,
        };
        assert!(!base_telem.has_consistent_domain_status());
        assert_eq!(
            encode_mcu_frame(&McuFrame::Telemetry(base_telem), &mut buf),
            Err(EncodeError::SerializeFailure)
        );
        // Raw postcard payload for Loaded (0x00) + domain: None (0x00):
        let mut loaded_none_payload = [0u8; 30];
        loaded_none_payload[0] = 0x00; // McuFrame::Telemetry
        loaded_none_payload[1] = 42;
        loaded_none_payload[2] = 0x00; // Option::None
        loaded_none_payload[3] = 0x00; // ParamLoadStatus::Loaded
        loaded_none_payload[4] = 0x03; // McuFailsafe
        loaded_none_payload[7..11].copy_from_slice(&1.0f32.to_le_bytes());
        loaded_none_payload[25] = 0x01;
        loaded_none_payload[26] = 0x02;
        let raw_loaded_none = encode_raw_payload_with_header(
            WIRE_PROTOCOL_VERSION,
            WireDirection::McuToCompanion.as_byte(),
            WIRE_SCHEMA_HASH,
            &loaded_none_payload,
            &mut buf,
        )
        .unwrap();
        assert_eq!(
            decode_mcu_frame(raw_loaded_none),
            Err(DecodeError::IntegrityOrDeserializeFailure)
        );
        let mut stream = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
        let mut seen_loaded_none = None;
        for &b in raw_loaded_none {
            if let Some(outcome) = stream.push_byte(b) {
                seen_loaded_none = Some(outcome);
            }
        }
        assert_eq!(
            seen_loaded_none,
            Some(Err(DecodeError::IntegrityOrDeserializeFailure))
        );

        for (status, status_disc) in failure_cases {
            for (domain, dom_disc) in [
                (VehicleDomain::Quadcopter, 0x00u8),
                (VehicleDomain::Rover, 0x01u8),
                (VehicleDomain::SurfaceBoat, 0x02u8),
            ] {
                let bad = McuTelemetry {
                    domain: Some(domain),
                    param_status: status,
                    ..base_telem
                };
                assert!(!bad.has_consistent_domain_status());
                assert_eq!(
                    encode_mcu_frame(&McuFrame::Telemetry(bad), &mut buf),
                    Err(EncodeError::SerializeFailure)
                );

                let mut bad_payload = [0u8; 31];
                bad_payload[0] = 0x00; // McuFrame::Telemetry
                bad_payload[1] = 42;
                bad_payload[2] = 0x01; // Option::Some
                bad_payload[3] = dom_disc;
                bad_payload[4] = status_disc;
                bad_payload[5] = 0x03; // McuFailsafe
                bad_payload[8..12].copy_from_slice(&1.0f32.to_le_bytes());
                bad_payload[26] = 0x01;
                bad_payload[27] = 0x02;
                let raw_bad = encode_raw_payload_with_header(
                    WIRE_PROTOCOL_VERSION,
                    WireDirection::McuToCompanion.as_byte(),
                    WIRE_SCHEMA_HASH,
                    &bad_payload,
                    &mut buf,
                )
                .unwrap();
                assert_eq!(
                    decode_mcu_frame(raw_bad),
                    Err(DecodeError::IntegrityOrDeserializeFailure)
                );
                let mut dec = McuFrameDecoder::<MAX_COBS_BODY_LEN>::new();
                let mut seen = None;
                for &b in raw_bad {
                    if let Some(outcome) = dec.push_byte(b) {
                        seen = Some(outcome);
                    }
                }
                assert_eq!(seen, Some(Err(DecodeError::IntegrityOrDeserializeFailure)));
            }
        }
    }

    // spec: wire-link / Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
    #[test]
    fn wire_v6_jointbus_worst_case_163b_180b_oracle_and_distinct_gains() {
        assert_eq!(WIRE_PROTOCOL_VERSION, 8);
        assert_eq!(MAX_JOINTS, 16);
        assert_eq!(JOINT_SLAB_BYTES, 32);

        // Alternating i16::MIN, i16::MAX, -32767, +32767, -1, 0, +1, 0x1234 across all 16 axes.
        let pos_q: [i16; 16] = [
            i16::MIN,
            i16::MAX,
            -32_767,
            32_767,
            -16_384,
            16_384,
            -1,
            0,
            1,
            0x1234,
            -0x1234,
            25_000,
            -25_000,
            i16::MIN,
            i16::MAX,
            -100,
        ];
        let vel_q: [i16; 16] = [
            i16::MAX,
            i16::MIN,
            12_345,
            -12_345,
            0,
            -1,
            1,
            32_767,
            -32_767,
            i16::MIN,
            i16::MAX,
            4_096,
            -4_096,
            20_000,
            -20_000,
            777,
        ];
        let trq_q: [i16; 16] = [
            -32_767,
            32_767,
            i16::MIN,
            i16::MAX,
            -5_555,
            5_555,
            0,
            1,
            -1,
            30_000,
            -30_000,
            1_024,
            -1_024,
            i16::MAX,
            i16::MIN,
            -42,
        ];
        let kp_scale: [u8; 16] = [
            0, 17, 34, 51, 68, 85, 102, 119, 136, 153, 170, 187, 204, 221, 238, 255,
        ];
        let kd_scale: [u8; 16] = [
            255, 240, 225, 210, 195, 180, 165, 150, 135, 120, 105, 90, 75, 60, 45, 0,
        ];
        let pos_le = pack_i16_slab_le(&pos_q);
        let vel_le = pack_i16_slab_le(&vel_q);
        let trq_le = pack_i16_slab_le(&trq_q);
        assert_eq!(unpack_i16_slab_le(&pos_le), pos_q);
        assert_eq!(unpack_i16_slab_le(&vel_le), vel_q);
        assert_eq!(unpack_i16_slab_le(&trq_le), trq_q);
        // Verify explicit little-endian byte order on axis 0 (i16::MIN = 0x8000 -> [0x00, 0x80])
        // and axis 9 (0x1234 -> [0x34, 0x12]).
        assert_eq!([pos_le[0], pos_le[1]], [0x00, 0x80]);
        assert_eq!([pos_le[18], pos_le[19]], [0x34, 0x12]);

        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];

        // 1. Worst-case CompanionFrame::Command(LeggedJointTargets) = 163 B raw payload.
        let targets = LeggedJointTargets {
            active_mask: u16::MAX,
            pos_le,
            vel_le,
            trq_le,
            kp_scale,
            kd_scale,
        };
        let cmd_targets = CompanionFrame::Command(CompanionCommand {
            seq: u32::MAX,
            mcu_session_nonce: u32::MAX,
            producer_mcu_us: u64::MAX,
            source_age_us: u64::MAX,
            mode: CompanionMode::LeggedJointTargets(targets),
        });
        let mut expected_targets_payload = [0u8; 163];
        let mut p = 0usize;
        expected_targets_payload[p] = 0x00; // CompanionFrame::Command
        p += 1;
        // u32::MAX varint (5 B) x 2
        let u32_max_v = [0xFF, 0xFF, 0xFF, 0xFF, 0x0F];
        expected_targets_payload[p..p + 5].copy_from_slice(&u32_max_v);
        p += 5;
        expected_targets_payload[p..p + 5].copy_from_slice(&u32_max_v);
        p += 5;
        // u64::MAX varint (10 B) x 2
        let u64_max_v = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01];
        expected_targets_payload[p..p + 10].copy_from_slice(&u64_max_v);
        p += 10;
        expected_targets_payload[p..p + 10].copy_from_slice(&u64_max_v);
        p += 10;
        expected_targets_payload[p] = 0x04; // CompanionMode::LeggedJointTargets
        p += 1;
        // u16::MAX varint (3 B)
        let u16_max_v = [0xFF, 0xFF, 0x03];
        expected_targets_payload[p..p + 3].copy_from_slice(&u16_max_v);
        p += 3;
        expected_targets_payload[p..p + 32].copy_from_slice(&pos_le);
        p += 32;
        expected_targets_payload[p..p + 32].copy_from_slice(&vel_le);
        p += 32;
        expected_targets_payload[p..p + 32].copy_from_slice(&trq_le);
        p += 32;
        expected_targets_payload[p..p + 16].copy_from_slice(&kp_scale);
        p += 16;
        expected_targets_payload[p..p + 16].copy_from_slice(&kd_scale);
        p += 16;
        assert_eq!(p, 163);
        assert!(p <= MAX_RAW_PAYLOAD_LEN);

        let w_targets = encode_companion_frame(&cmd_targets, &mut buf).unwrap();
        assert!(w_targets.len() <= MAX_WIRE_FRAME_LEN);
        assert_eq!(w_targets.last(), Some(&0x00));
        assert!(!w_targets[..w_targets.len() - 1].contains(&0x00));
        assert_matches_oracle_wire(
            w_targets,
            WireDirection::CompanionToMcu,
            &expected_targets_payload,
        );
        assert_eq!(decode_companion_frame(w_targets), Ok(cmd_targets));

        // 2. CompanionMode::BellyFlopPerch (discriminant 0x05)
        let cmd_perch = CompanionFrame::Command(CompanionCommand {
            seq: 9,
            mcu_session_nonce: 5,
            producer_mcu_us: 10,
            source_age_us: 0,
            mode: CompanionMode::BellyFlopPerch,
        });
        let w_perch = encode_companion_frame(&cmd_perch, &mut buf).unwrap();
        assert_matches_oracle_wire(
            w_perch,
            WireDirection::CompanionToMcu,
            &[0x00, 0x09, 0x05, 0x0A, 0x00, 0x05],
        );
        assert_eq!(decode_companion_frame(w_perch), Ok(cmd_perch));

        // 3. Worst-case McuFrame::JointTelemetry = 180 B raw payload (including both 16-byte gain arrays).
        let temp_c: [i8; 16] = [
            -40, -10, 0, 15, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 85, 127,
        ];
        let fault: [u8; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 255];
        let jt = JointTelemetry {
            uptime_us: u64::MAX,
            active_mask: u16::MAX,
            pos_le,
            vel_le,
            trq_le,
            kp_scale,
            kd_scale,
            vbus_mv: [u16::MAX, u16::MAX],
            temp_c,
            fault,
        };
        let jt_frame = McuFrame::JointTelemetry(jt);
        let mut expected_jt_payload = [0u8; 180];
        let mut j = 0usize;
        expected_jt_payload[j] = 0x03; // McuFrame::JointTelemetry
        j += 1;
        expected_jt_payload[j..j + 10].copy_from_slice(&u64_max_v);
        j += 10;
        expected_jt_payload[j..j + 3].copy_from_slice(&u16_max_v);
        j += 3;
        expected_jt_payload[j..j + 32].copy_from_slice(&pos_le);
        j += 32;
        expected_jt_payload[j..j + 32].copy_from_slice(&vel_le);
        j += 32;
        expected_jt_payload[j..j + 32].copy_from_slice(&trq_le);
        j += 32;
        expected_jt_payload[j..j + 16].copy_from_slice(&kp_scale);
        j += 16;
        expected_jt_payload[j..j + 16].copy_from_slice(&kd_scale);
        j += 16;
        expected_jt_payload[j..j + 3].copy_from_slice(&u16_max_v);
        j += 3;
        expected_jt_payload[j..j + 3].copy_from_slice(&u16_max_v);
        j += 3;
        for &tc in &temp_c {
            expected_jt_payload[j] = tc as u8;
            j += 1;
        }
        expected_jt_payload[j..j + 16].copy_from_slice(&fault);
        j += 16;
        assert_eq!(j, 180);
        assert!(j <= MAX_RAW_PAYLOAD_LEN);

        let w_jt = encode_mcu_frame(&jt_frame, &mut buf).unwrap();
        assert!(w_jt.len() <= MAX_WIRE_FRAME_LEN);
        assert_eq!(w_jt.last(), Some(&0x00));
        assert!(!w_jt[..w_jt.len() - 1].contains(&0x00));
        assert_matches_oracle_wire(w_jt, WireDirection::McuToCompanion, &expected_jt_payload);
        assert_eq!(decode_mcu_frame(w_jt), Ok(jt_frame));
    }

    // spec: wire-link / Wire v6 16-axis fixed-LE JointBus framing and high-speed trunk support
    #[test]
    fn wire_v6_jointbus_quantizer_endpoints_min_clamp_and_out_of_range_rejection() {
        // Position (±2π rad): endpoints encode as ±32767, 0 -> 0, -32768 decodes to -2π (never below).
        assert_eq!(quantize_joint_pos_rad(0.0), Some(0));
        assert_eq!(quantize_joint_pos_rad(-0.0), Some(0));
        assert_eq!(quantize_joint_pos_rad(JOINT_POS_MAX_RAD), Some(32_767));
        assert_eq!(quantize_joint_pos_rad(-JOINT_POS_MAX_RAD), Some(-32_767));
        assert_eq!(dequantize_joint_pos_rad(0), 0.0);
        assert_eq!(dequantize_joint_pos_rad(32_767), JOINT_POS_MAX_RAD);
        assert_eq!(dequantize_joint_pos_rad(-32_767), -JOINT_POS_MAX_RAD);
        assert_eq!(dequantize_joint_pos_rad(i16::MIN), -JOINT_POS_MAX_RAD);
        assert!(dequantize_joint_pos_rad(i16::MIN) >= -JOINT_POS_MAX_RAD);
        let half_pos = quantize_joint_pos_rad(core::f32::consts::PI).unwrap();
        assert_eq!(half_pos, 16_384);
        assert!((dequantize_joint_pos_rad(half_pos) - core::f32::consts::PI).abs() <= 0.000_2);
        let neg_half_pos = quantize_joint_pos_rad(-core::f32::consts::PI).unwrap();
        assert_eq!(neg_half_pos, -16_384);
        assert!((dequantize_joint_pos_rad(neg_half_pos) + core::f32::consts::PI).abs() <= 0.000_2);
        for bad in [
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            JOINT_POS_MAX_RAD + 1e-3,
            -(JOINT_POS_MAX_RAD + 1e-3),
        ] {
            assert_eq!(quantize_joint_pos_rad(bad), None);
        }

        // Velocity (±60 rad/s)
        assert_eq!(quantize_joint_vel_rad_s(0.0), Some(0));
        assert_eq!(quantize_joint_vel_rad_s(60.0), Some(32_767));
        assert_eq!(quantize_joint_vel_rad_s(-60.0), Some(-32_767));
        assert_eq!(dequantize_joint_vel_rad_s(0), 0.0);
        assert_eq!(dequantize_joint_vel_rad_s(32_767), 60.0);
        assert_eq!(dequantize_joint_vel_rad_s(-32_767), -60.0);
        assert_eq!(dequantize_joint_vel_rad_s(i16::MIN), -60.0);
        assert!(dequantize_joint_vel_rad_s(i16::MIN) >= -60.0);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 60.001, -60.001] {
            assert_eq!(quantize_joint_vel_rad_s(bad), None);
        }

        // Torque (±60 N·m)
        assert_eq!(quantize_joint_trq_nm(0.0), Some(0));
        assert_eq!(quantize_joint_trq_nm(60.0), Some(32_767));
        assert_eq!(quantize_joint_trq_nm(-60.0), Some(-32_767));
        assert_eq!(dequantize_joint_trq_nm(0), 0.0);
        assert_eq!(dequantize_joint_trq_nm(32_767), 60.0);
        assert_eq!(dequantize_joint_trq_nm(-32_767), -60.0);
        assert_eq!(dequantize_joint_trq_nm(i16::MIN), -60.0);
        assert!(dequantize_joint_trq_nm(i16::MIN) >= -60.0);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 60.001, -60.001] {
            assert_eq!(quantize_joint_trq_nm(bad), None);
        }

        // Gain scale (0.0..=2.0 -> 0..=255)
        assert_eq!(quantize_gain_scale(0.0), Some(0));
        assert_eq!(quantize_gain_scale(-0.0), Some(0));
        assert_eq!(quantize_gain_scale(1.0), Some(128));
        assert_eq!(quantize_gain_scale(2.0), Some(255));
        assert_eq!(dequantize_gain_scale(0), 0.0);
        assert_eq!(dequantize_gain_scale(255), 2.0);
        assert!((dequantize_gain_scale(128) - (128.0 * 2.0 / 255.0)).abs() <= 1e-6);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -0.001, 2.001] {
            assert_eq!(quantize_gain_scale(bad), None);
        }

        // Struct physical constructors & decode accessors
        let mut pos = [0.0f32; MAX_JOINTS];
        let mut vel = [0.0f32; MAX_JOINTS];
        let mut trq = [0.0f32; MAX_JOINTS];
        let mut kp = [1.0f32; MAX_JOINTS];
        let mut kd = [2.0f32; MAX_JOINTS];
        pos[0] = JOINT_POS_MAX_RAD;
        pos[1] = -JOINT_POS_MAX_RAD;
        vel[0] = 60.0;
        vel[1] = -60.0;
        trq[0] = 60.0;
        trq[1] = -60.0;
        kp[0] = 0.0;
        kd[1] = 0.0;
        let t = LeggedJointTargets::from_physical(0x1FFF, &pos, &vel, &trq, &kp, &kd).unwrap();
        assert_eq!(t.pos_rad()[0], JOINT_POS_MAX_RAD);
        assert_eq!(t.pos_rad()[1], -JOINT_POS_MAX_RAD);
        assert_eq!(t.vel_rad_s()[0], 60.0);
        assert_eq!(t.vel_rad_s()[1], -60.0);
        assert_eq!(t.trq_nm()[0], 60.0);
        assert_eq!(t.trq_nm()[1], -60.0);
        assert_eq!(t.kp_scale_f32()[0], 0.0);
        assert!((t.kp_scale_f32()[1] - (128.0 * 2.0 / 255.0)).abs() <= 1e-6);
        assert_eq!(t.kd_scale_f32()[0], 2.0);
        assert_eq!(t.kd_scale_f32()[1], 0.0);

        let jt = JointTelemetry::from_physical(
            42_000,
            0x0FFF,
            &pos,
            &vel,
            &trq,
            &kp,
            &kd,
            [19_200, 19_100],
            [35; 16],
            [0; 16],
        )
        .unwrap();
        assert_eq!(jt.pos_rad()[0], JOINT_POS_MAX_RAD);
        assert_eq!(jt.pos_rad()[1], -JOINT_POS_MAX_RAD);
        assert_eq!(jt.vel_rad_s()[0], 60.0);
        assert_eq!(jt.trq_nm()[0], 60.0);
        assert_eq!(jt.kp_scale_f32()[0], 0.0);
        assert!((jt.kp_scale_f32()[1] - (128.0 * 2.0 / 255.0)).abs() <= 1e-6);
        assert_eq!(jt.kd_scale_f32()[0], 2.0);

        // Out-of-range element on any axis rejects the whole struct.
        pos[15] = JOINT_POS_MAX_RAD + 0.01;
        assert_eq!(
            LeggedJointTargets::from_physical(0xFFFF, &pos, &vel, &trq, &kp, &kd),
            None
        );
        assert_eq!(
            JointTelemetry::from_physical(
                42_000,
                0xFFFF,
                &pos,
                &vel,
                &trq,
                &kp,
                &kd,
                [19_200, 19_100],
                [35; 16],
                [0; 16],
            ),
            None
        );
    }

    // spec: wire-link / Wire v7 one-shot ArmRequest frame, MCU Pong echo check, and wrapping Hello arm-seq floor
    #[test]
    fn wire_v7_arm_request_and_hello_last_arm_seq_worst_case_oracle_and_v6_rejected() {
        assert_eq!(WIRE_PROTOCOL_VERSION, 8);
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let u32_max_v = [0xFF, 0xFF, 0xFF, 0xFF, 0x0F];
        let u64_max_v = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01];

        // Worst-case ArmRequestFrame: 1 B tag + 5 B + 5 B + 10 B + 5 B + 10 B = 36 B raw (<= 48 B COBS).
        let max_arm = CompanionFrame::ArmRequest(ArmRequestFrame {
            seq: u32::MAX,
            mcu_session_nonce: u32::MAX,
            timestamp_us: u64::MAX,
            sync_ping_seq: u32::MAX,
            sync_t3_mcu_us: u64::MAX,
        });
        let mut expected_arm = [0u8; 36];
        let mut p = 0;
        expected_arm[p] = 0x03; // CompanionFrame::ArmRequest
        p += 1;
        expected_arm[p..p + 5].copy_from_slice(&u32_max_v);
        p += 5;
        expected_arm[p..p + 5].copy_from_slice(&u32_max_v);
        p += 5;
        expected_arm[p..p + 10].copy_from_slice(&u64_max_v);
        p += 10;
        expected_arm[p..p + 5].copy_from_slice(&u32_max_v);
        p += 5;
        expected_arm[p..p + 10].copy_from_slice(&u64_max_v);
        p += 10;
        assert_eq!(p, 36);

        let w_arm = encode_companion_frame(&max_arm, &mut buf).unwrap();
        assert!(w_arm.len() <= 48);
        assert_eq!(w_arm.last(), Some(&0x00));
        assert!(!w_arm[..w_arm.len() - 1].contains(&0x00));
        assert_matches_oracle_wire(w_arm, WireDirection::CompanionToMcu, &expected_arm);
        assert_eq!(decode_companion_frame(w_arm), Ok(max_arm));

        // Worst-case HelloFrame::current_with_arm_seq(u32::MAX, Some(u32::MAX)).
        let max_hello = McuFrame::Hello(HelloFrame {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: u32::MAX,
            build_id: u64::MAX,
            session_nonce: u32::MAX,
            last_arm_seq: Some(u32::MAX),
        });
        let mut expected_hello = [0u8; 28];
        let mut h = 0;
        expected_hello[h] = 0x02; // McuFrame::Hello
        h += 1;
        expected_hello[h] = WIRE_PROTOCOL_VERSION;
        h += 1;
        expected_hello[h..h + 5].copy_from_slice(&u32_max_v);
        h += 5;
        expected_hello[h..h + 10].copy_from_slice(&u64_max_v);
        h += 10;
        expected_hello[h..h + 5].copy_from_slice(&u32_max_v);
        h += 5;
        expected_hello[h] = 0x01; // Option::Some
        h += 1;
        expected_hello[h..h + 5].copy_from_slice(&u32_max_v);
        h += 5;
        assert_eq!(h, 28);

        let w_hello = encode_mcu_frame(&max_hello, &mut buf).unwrap();
        assert!(w_hello.len() <= 48);
        assert_matches_oracle_wire(w_hello, WireDirection::McuToCompanion, &expected_hello);
        assert_eq!(decode_mcu_frame(w_hello), Ok(max_hello));

        // Wire v6 frame rejected pre-deserialize with UnsupportedVersion(6) in both directions.
        let v6_comp = encode_raw_payload_with_header(
            6,
            WireDirection::CompanionToMcu.as_byte(),
            WIRE_SCHEMA_HASH,
            &[0x03, 0x01],
            &mut buf,
        )
        .unwrap();
        assert_eq!(
            decode_companion_frame(v6_comp),
            Err(DecodeError::UnsupportedVersion(6))
        );
        let v6_mcu = encode_raw_payload_with_header(
            6,
            WireDirection::McuToCompanion.as_byte(),
            WIRE_SCHEMA_HASH,
            &[0x02, 0x06],
            &mut buf,
        )
        .unwrap();
        assert_eq!(
            decode_mcu_frame(v6_mcu),
            Err(DecodeError::UnsupportedVersion(6))
        );
    }

    // spec: wire-link / Wire v8 read-only ParamSnapshot frame and McuTelemetry arm_blockers
    #[test]
    fn wire_v8_param_snapshot_and_arm_blockers_golden_oracle_validation_and_v7_rejected() {
        assert_eq!(WIRE_PROTOCOL_VERSION, 8);
        assert_eq!(ARM_BLOCKER_KNOWN_MASK, 0x01FF);
        let mut buf = [0u8; MAX_WIRE_FRAME_LEN];
        let u32_max_v = [0xFF, 0xFF, 0xFF, 0xFF, 0x0F];
        let u32_max_minus_1_v = [0xFE, 0xFF, 0xFF, 0xFF, 0x0F];
        let u16_max_v = [0xFF, 0xFF, 0x03];

        // 1. McuTelemetry with each valid arm_blockers bit (0..=8) and full known mask matches oracle.
        for mask in [
            0u16,
            ARM_BLOCKER_PARAMS_NOT_LOADED,
            ARM_BLOCKER_VEHICLE_NOT_STATIONARY,
            ARM_BLOCKER_RC_LINK_LOST,
            ARM_BLOCKER_RC_PROPULSION_NOT_IDLE,
            ARM_BLOCKER_RC_ARM_SWITCH_HOT,
            ARM_BLOCKER_MISSING_PRIOR_COMPANION_DISARM,
            ARM_BLOCKER_RC_ARM_SWITCH_LOW,
            ARM_BLOCKER_COMPANION_SETPOINT_NOT_NEUTRAL,
            ARM_BLOCKER_RC_CLEAN_DISARM_PENDING,
            ARM_BLOCKER_KNOWN_MASK,
        ] {
            let telem = McuTelemetry {
                uptime_us: 7,
                domain: Some(VehicleDomain::Rover),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::McuFailsafe,
                armed: false,
                arm_blockers: mask,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 13,
                loop_dt_us: 8,
                max_loop_dt_us: 9,
                failsafe_count: 10,
                crc_error_count: 11,
                schema_mismatch_count: 12,
            };
            assert!(telem.has_valid_arm_blockers());
            let mut expected = [0u8; 32];
            let mut p = 0;
            expected[p] = 0x00; // McuFrame::Telemetry
            p += 1;
            expected[p] = 0x07; // uptime_us
            p += 1;
            expected[p] = 0x01; // Some
            p += 1;
            expected[p] = 0x01; // Rover
            p += 1;
            expected[p] = 0x00; // Loaded
            p += 1;
            expected[p] = 0x03; // McuFailsafe
            p += 1;
            expected[p] = 0x00; // armed = false
            p += 1;
            // Independent LEB128 encoding for u16 mask <= 0x01FF (1 or 2 bytes).
            if mask < 0x80 {
                expected[p] = mask as u8;
                p += 1;
            } else {
                expected[p] = ((mask & 0x7F) as u8) | 0x80;
                expected[p + 1] = (mask >> 7) as u8;
                p += 2;
            }
            expected[p..p + 4].copy_from_slice(&1.0f32.to_le_bytes());
            p += 16;
            expected[p] = 0x00; // ImuTelemetry::Unavailable
            p += 1;
            expected[p] = 0x0D;
            expected[p + 1] = 0x08;
            expected[p + 2] = 0x09;
            expected[p + 3] = 0x0A;
            expected[p + 4] = 0x0B;
            expected[p + 5] = 0x0C;
            p += 6;
            let frame = McuFrame::Telemetry(telem);
            let wire = encode_mcu_frame(&frame, &mut buf).unwrap();
            assert!(wire.len() <= MAX_WIRE_FRAME_LEN);
            assert_matches_oracle_wire(wire, WireDirection::McuToCompanion, &expected[..p]);
            assert_eq!(decode_mcu_frame(wire), Ok(frame));
        }

        // Reserved arm_blockers bits (9..=15) fail both encode and raw-framed decode.
        for bit in 9u16..16 {
            let bad_mask = 1u16 << bit;
            let bad_telem = McuTelemetry {
                uptime_us: 7,
                domain: Some(VehicleDomain::Rover),
                param_status: ParamLoadStatus::Loaded,
                active_authority: ControlAuthority::McuFailsafe,
                armed: false,
                arm_blockers: bad_mask,
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1,
                max_loop_dt_us: 2,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            };
            assert!(!bad_telem.has_valid_arm_blockers());
            assert_eq!(
                encode_mcu_frame(&McuFrame::Telemetry(bad_telem), &mut buf),
                Err(EncodeError::SerializeFailure)
            );
            let mut raw = [0u8; MAX_RAW_PAYLOAD_LEN];
            let used = postcard::to_slice(&McuFrame::Telemetry(bad_telem), &mut raw).unwrap();
            let forged = encode_raw_payload_with_header(
                WIRE_PROTOCOL_VERSION,
                WireDirection::McuToCompanion.as_byte(),
                WIRE_SCHEMA_HASH,
                used,
                &mut buf,
            )
            .unwrap();
            assert_eq!(
                decode_mcu_frame(forged),
                Err(DecodeError::IntegrityOrDeserializeFailure)
            );
        }

        // 2. Worst-case Loaded ParamSnapshot: exact 137 B raw (<= 150 B COBS) matching bitwise oracle.
        let distinct_gains: [f32; 20] = [
            0.52, 0.34, 0.44, 0.55, 2.25, 0.21, 0.14, 4.75, 0.16, 0.26, 6.25, 1.95, 0.31, 0.27,
            1.45, 4.25, 1.55, 0.36, 0.29, 0.18,
        ];
        let vals = ParamSnapshotValues {
            gyro_bias_rad_s: [-0.015, 0.025, -0.005],
            accel_bias_m_s2: [0.12, -0.24, 0.36],
            accel_scale: [1.01, 0.99, 1.02],
            imu_rotation: 1,
            vehicle_domain: 4,
            actuator_pwm_hz: u16::MAX,
            rc_receiver_mode: 3,
            rc_policy: 1,
            trunk_baud: 1,
            gains: distinct_gains,
        };
        let loaded_snap = ParamSnapshot {
            session_nonce: u32::MAX,
            param_status: ParamLoadStatus::Loaded,
            generation: u32::MAX - 1,
            values: Some(vals),
        };
        assert!(loaded_snap.is_valid());
        let mut expected_loaded = [0u8; 137];
        let mut k = 0;
        expected_loaded[k] = 0x04; // McuFrame::ParamSnapshot
        k += 1;
        expected_loaded[k..k + 5].copy_from_slice(&u32_max_v);
        k += 5;
        expected_loaded[k] = 0x00; // ParamLoadStatus::Loaded
        k += 1;
        expected_loaded[k..k + 5].copy_from_slice(&u32_max_minus_1_v);
        k += 5;
        expected_loaded[k] = 0x01; // Option::Some
        k += 1;
        for f in vals.gyro_bias_rad_s {
            expected_loaded[k..k + 4].copy_from_slice(&f.to_le_bytes());
            k += 4;
        }
        for f in vals.accel_bias_m_s2 {
            expected_loaded[k..k + 4].copy_from_slice(&f.to_le_bytes());
            k += 4;
        }
        for f in vals.accel_scale {
            expected_loaded[k..k + 4].copy_from_slice(&f.to_le_bytes());
            k += 4;
        }
        expected_loaded[k] = vals.imu_rotation;
        k += 1;
        expected_loaded[k] = vals.vehicle_domain;
        k += 1;
        expected_loaded[k..k + 3].copy_from_slice(&u16_max_v);
        k += 3;
        expected_loaded[k] = vals.rc_receiver_mode;
        k += 1;
        expected_loaded[k] = vals.rc_policy;
        k += 1;
        expected_loaded[k] = vals.trunk_baud;
        k += 1;
        for f in vals.gains {
            expected_loaded[k..k + 4].copy_from_slice(&f.to_le_bytes());
            k += 4;
        }
        assert_eq!(k, 137);
        let wire_loaded =
            encode_mcu_frame(&McuFrame::ParamSnapshot(loaded_snap), &mut buf).unwrap();
        assert!(wire_loaded.len() <= 150);
        assert_eq!(wire_loaded.last(), Some(&0x00));
        assert!(!wire_loaded[..wire_loaded.len() - 1].contains(&0x00));
        assert_matches_oracle_wire(wire_loaded, WireDirection::McuToCompanion, &expected_loaded);
        assert_eq!(
            decode_mcu_frame(wire_loaded),
            Ok(McuFrame::ParamSnapshot(loaded_snap))
        );

        // 3. Every non-Loaded ParamSnapshot carries values: None (<= 13 B raw) matching oracle.
        for (status, disc, generation) in [
            (ParamLoadStatus::UnsupportedNewerVersion, 0x01u8, 42u32),
            (ParamLoadStatus::CorruptUnrecovered, 0x02u8, 0u32),
            (ParamLoadStatus::FlashReadFailed, 0x03u8, 0u32),
        ] {
            let err_snap = ParamSnapshot {
                session_nonce: 9,
                param_status: status,
                generation,
                values: None,
            };
            assert!(err_snap.is_valid());
            let expected_err = [0x04, 9, disc, generation as u8, 0x00];
            let wire_err = encode_mcu_frame(&McuFrame::ParamSnapshot(err_snap), &mut buf).unwrap();
            assert!(wire_err.len() <= 24);
            assert_matches_oracle_wire(wire_err, WireDirection::McuToCompanion, &expected_err);
            assert_eq!(
                decode_mcu_frame(wire_err),
                Ok(McuFrame::ParamSnapshot(err_snap))
            );
        }

        // 4. Invalid/inconsistent ParamSnapshots fail both encode and raw-framed decode.
        let mut invalid_cases = [
            ParamSnapshot {
                session_nonce: 0,
                ..loaded_snap
            },
            ParamSnapshot {
                values: None,
                ..loaded_snap
            },
            ParamSnapshot {
                param_status: ParamLoadStatus::CorruptUnrecovered,
                ..loaded_snap
            },
            ParamSnapshot {
                param_status: ParamLoadStatus::UnsupportedNewerVersion,
                ..loaded_snap
            },
            ParamSnapshot {
                param_status: ParamLoadStatus::FlashReadFailed,
                ..loaded_snap
            },
            ParamSnapshot {
                generation: 0,
                ..loaded_snap
            },
            ParamSnapshot {
                generation: u32::MAX,
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    imu_rotation: 2,
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    vehicle_domain: 5,
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    actuator_pwm_hz: 49,
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    rc_receiver_mode: 4,
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    rc_policy: 2,
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    trunk_baud: 2,
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    gyro_bias_rad_s: [f32::NAN, 0.0, 0.0],
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    accel_bias_m_s2: [0.0, f32::INFINITY, 0.0],
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    accel_scale: [1.0, 0.0, 1.0],
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    gains: {
                        let mut g = distinct_gains;
                        g[0] = 1.0; // hover >= 1.0
                        g
                    },
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    gains: {
                        let mut g = distinct_gains;
                        g[1] = g[2] + 0.01; // descent > max_descent
                        g
                    },
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    gains: {
                        let mut g = distinct_gains;
                        g[2] = g[0]; // max_descent >= hover
                        g
                    },
                    ..vals
                }),
                ..loaded_snap
            },
            ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    gains: {
                        let mut g = distinct_gains;
                        g[19] = 0.0; // non-positive gain
                        g
                    },
                    ..vals
                }),
                ..loaded_snap
            },
        ];
        for bad in &mut invalid_cases {
            assert!(!bad.is_valid());
            assert_eq!(
                encode_mcu_frame(&McuFrame::ParamSnapshot(*bad), &mut buf),
                Err(EncodeError::SerializeFailure)
            );
            let mut raw = [0u8; MAX_RAW_PAYLOAD_LEN];
            let used = postcard::to_slice(&McuFrame::ParamSnapshot(*bad), &mut raw).unwrap();
            let forged = encode_raw_payload_with_header(
                WIRE_PROTOCOL_VERSION,
                WireDirection::McuToCompanion.as_byte(),
                WIRE_SCHEMA_HASH,
                used,
                &mut buf,
            )
            .unwrap();
            assert_eq!(
                decode_mcu_frame(forged),
                Err(DecodeError::IntegrityOrDeserializeFailure)
            );
        }

        // 5. Wire v7 rejected pre-deserialize with UnsupportedVersion(7) in both directions.
        let v7_comp = encode_raw_payload_with_header(
            7,
            WireDirection::CompanionToMcu.as_byte(),
            WIRE_SCHEMA_HASH,
            &[0x01, 0x01, 0x02],
            &mut buf,
        )
        .unwrap();
        assert_eq!(
            decode_companion_frame(v7_comp),
            Err(DecodeError::UnsupportedVersion(7))
        );
        let v7_mcu = encode_raw_payload_with_header(
            7,
            WireDirection::McuToCompanion.as_byte(),
            WIRE_SCHEMA_HASH,
            &[0x02, 0x07],
            &mut buf,
        )
        .unwrap();
        assert_eq!(
            decode_mcu_frame(v7_mcu),
            Err(DecodeError::UnsupportedVersion(7))
        );

        // 6. ParamSnapshot::expected_domain maps Loaded domains 0..=4 and fails closed on
        //    non-Loaded or out-of-range domain IDs.
        for (raw, expected) in [
            (0u8, Some(VehicleDomain::Quadcopter)),
            (1, Some(VehicleDomain::Rover)),
            (2, Some(VehicleDomain::SurfaceBoat)),
            (3, Some(VehicleDomain::Biped)),
            (4, Some(VehicleDomain::Quadruped)),
            (5, None),
        ] {
            let s = ParamSnapshot {
                values: Some(ParamSnapshotValues {
                    vehicle_domain: raw,
                    ..vals
                }),
                ..loaded_snap
            };
            assert_eq!(s.expected_domain(), expected);
        }
        assert_eq!(
            ParamSnapshot {
                param_status: ParamLoadStatus::CorruptUnrecovered,
                values: Some(vals),
                ..loaded_snap
            }
            .expected_domain(),
            None
        );
        assert_eq!(
            ParamSnapshot {
                param_status: ParamLoadStatus::Loaded,
                values: None,
                ..loaded_snap
            }
            .expected_domain(),
            None
        );
    }
}
