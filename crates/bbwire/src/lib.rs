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
pub const WIRE_PROTOCOL_VERSION: u8 = 5;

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
    pub quat_wxyz: [f32; 4],
    pub imu: ImuTelemetry,
    pub imu_fault_count: u32,
    pub loop_dt_us: u16,
    pub max_loop_dt_us: u16,
    pub failsafe_count: u32,
    pub crc_error_count: u32,
    pub schema_mismatch_count: u32,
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
pub struct HelloFrame {
    pub wire_version: u8,
    pub schema_hash: u32,
    pub build_id: u64,
    pub session_nonce: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum CompanionFrame {
    Command(CompanionCommand),
    Ping(PingFrame),
    Hello(HelloFrame),
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum McuFrame {
    Telemetry(McuTelemetry),
    Pong(PongFrame),
    Hello(HelloFrame),
}
// END_WIRE_SCHEMA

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

impl HelloFrame {
    #[inline]
    #[must_use]
    pub const fn current(session_nonce: u32) -> Self {
        Self {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: WIRE_SCHEMA_HASH,
            build_id: WIRE_BUILD_ID,
            session_nonce,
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

    fn sample_companion_frames() -> [CompanionFrame; 3] {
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
            "pubenumVehicleDomain{Quadcopter,Rover,SurfaceBoat,}",
            "pubstructCompanionCommand{pubseq:u32,pubmcu_session_nonce:u32,pubproducer_mcu_us:u64,pubsource_age_us:u64,pubmode:CompanionMode,}",
            "pubenumCompanionMode{Disarmed,",
            "TeleopVelocity{vx_m_s:f32,vy_m_s:f32,vz_m_s:f32,yaw_rate_rad_s:f32,},",
            "AutonomousVelocity{vx_m_s:f32,vy_m_s:f32,vz_m_s:f32,yaw_rate_rad_s:f32,},",
            "HoldPosition,}",
            "pubenumControlAuthority{DirectCrsfOverride,CompanionTeleop,CompanionAutonomous,McuFailsafe,}",
            "pubenumImuTelemetry{Unavailable,",
            "Sample{sample_mcu_us:u64,latest_read_ok:bool,body_rates_rad_s:[f32;3],accel_body_m_s2:[f32;3],temp_c:f32,},}",
            "pubenumParamLoadStatus{Loaded,UnsupportedNewerVersion,CorruptUnrecovered,FlashReadFailed,}",
            "pubstructMcuTelemetry{pubuptime_us:u64,pubdomain:Option<VehicleDomain>,",
            "pubparam_status:ParamLoadStatus,",
            "pubactive_authority:ControlAuthority,pubarmed:bool,pubquat_wxyz:[f32;4],",
            "pubimu:ImuTelemetry,pubimu_fault_count:u32,publoop_dt_us:u16,",
            "pubmax_loop_dt_us:u16,pubfailsafe_count:u32,pubcrc_error_count:u32,pubschema_mismatch_count:u32,}",
            "pubstructPingFrame{pubping_seq:u32,pubt1_companion_tx_us:u64,}",
            "pubstructPongFrame{pubping_seq:u32,pubt1_companion_tx_us:u64,pubt2_mcu_rx_us:u64,pubt3_mcu_tx_us:u64,}",
            "pubstructHelloFrame{pubwire_version:u8,pubschema_hash:u32,pubbuild_id:u64,pubsession_nonce:u32,}",
            "pubenumCompanionFrame{Command(CompanionCommand),Ping(PingFrame),Hello(HelloFrame),}",
            "pubenumMcuFrame{Telemetry(McuTelemetry),Pong(PongFrame),Hello(HelloFrame),}"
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
        });
        let whello = encode_companion_frame(&c_hello, &mut buf).unwrap();
        assert_matches_oracle_wire(
            whello,
            WireDirection::CompanionToMcu,
            &[0x02, 0x02, 0x03, 0x04, 0x05],
        );
        assert_eq!(decode_companion_frame(whello), Ok(c_hello));

        // 2. McuFrame variants + ALL 3 VehicleDomain variants (`0..=2`) + ALL 4 ControlAuthority variants (`0..=3`):
        let domain_cases = [
            (VehicleDomain::Quadcopter, 0x00u8),
            (VehicleDomain::Rover, 0x01u8),
            (VehicleDomain::SurfaceBoat, 0x02u8),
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
                    quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                    imu: ImuTelemetry::Unavailable,
                    imu_fault_count: 13,
                    loop_dt_us: 8,
                    max_loop_dt_us: 9,
                    failsafe_count: 10,
                    crc_error_count: 11,
                    schema_mismatch_count: 12,
                });
                let mut expected_unavail_payload = [0u8; 30];
                expected_unavail_payload[0] = 0x00; // McuFrame::Telemetry discriminant = 0
                expected_unavail_payload[1] = 0x07; // uptime_us = 7
                expected_unavail_payload[2] = 0x01; // Option::Some
                expected_unavail_payload[3] = dom_disc;
                expected_unavail_payload[4] = 0x00; // ParamLoadStatus::Loaded
                expected_unavail_payload[5] = auth_disc;
                expected_unavail_payload[6] = 0x01; // armed = true
                expected_unavail_payload[7..11].copy_from_slice(&1.0f32.to_le_bytes()); // quat[0] = 1.0, rest 0.0
                expected_unavail_payload[23] = 0x00; // ImuTelemetry::Unavailable discriminant = 0
                expected_unavail_payload[24] = 0x0D; // imu_fault_count = 13
                expected_unavail_payload[25] = 0x08; // loop_dt_us = 8
                expected_unavail_payload[26] = 0x09; // max_loop_dt_us = 9
                expected_unavail_payload[27] = 0x0A; // failsafe_count = 10
                expected_unavail_payload[28] = 0x0B; // crc_error_count = 11
                expected_unavail_payload[29] = 0x0C; // schema_mismatch_count = 12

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
                let mut expected_sample_payload = [0u8; 60];
                expected_sample_payload[0] = 0x00; // McuFrame::Telemetry discriminant = 0
                expected_sample_payload[1] = 0x07; // uptime_us = 7
                expected_sample_payload[2] = 0x01; // Option::Some
                expected_sample_payload[3] = dom_disc;
                expected_sample_payload[4] = 0x00; // ParamLoadStatus::Loaded
                expected_sample_payload[5] = auth_disc;
                expected_sample_payload[6] = 0x01; // armed = true
                expected_sample_payload[7..11].copy_from_slice(&1.0f32.to_le_bytes()); // quat[0] = 1.0, rest 0.0
                expected_sample_payload[23] = 0x01; // ImuTelemetry::Sample discriminant = 1
                expected_sample_payload[24] = 0x06; // sample_mcu_us = 6
                expected_sample_payload[25] = 0x01; // latest_read_ok = true
                expected_sample_payload[50..54].copy_from_slice(&25.0f32.to_le_bytes()); // temp_c = 25.0
                expected_sample_payload[54] = 0x0D; // imu_fault_count = 13
                expected_sample_payload[55] = 0x08; // loop_dt_us = 8
                expected_sample_payload[56] = 0x09; // max_loop_dt_us = 9
                expected_sample_payload[57] = 0x0A; // failsafe_count = 10
                expected_sample_payload[58] = 0x0B; // crc_error_count = 11
                expected_sample_payload[59] = 0x0C; // schema_mismatch_count = 12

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

        // McuFrame::Hello(2)
        let m_hello = McuFrame::Hello(HelloFrame {
            wire_version: 2,
            schema_hash: 3,
            build_id: 4,
            session_nonce: 6,
        });
        let wmhello = encode_mcu_frame(&m_hello, &mut buf).unwrap();
        assert_matches_oracle_wire(
            wmhello,
            WireDirection::McuToCompanion,
            &[0x02, 0x02, 0x03, 0x04, 0x06],
        );
        assert_eq!(decode_mcu_frame(wmhello), Ok(m_hello));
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

        // 4. Legacy Wire v2 (`version = 2`), Wire v3 (`version = 3`), and Wire v4 (`version = 4`)
        //    frames fail closed at byte 0 with `UnsupportedVersion(2|3|4)`
        //    (`is_protocol_mismatch() == true`) in both directions, while upgraded Wire v5
        //    (`WIRE_PROTOCOL_VERSION == 5`) peers interoperate cleanly.
        assert_eq!(WIRE_PROTOCOL_VERSION, 5);
        assert_ne!(WIRE_SCHEMA_HASH, 0xa64a_ee57);
        assert_ne!(WIRE_SCHEMA_HASH, 0x0181_faa8);
        assert_ne!(WIRE_SCHEMA_HASH, 0x1895_2364);
        for (legacy_ver, legacy_hash) in [
            (2u8, 0xa64a_ee57u32),
            (3u8, 0x0181_faa8u32),
            (4u8, 0x1895_2364u32),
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
        assert_eq!(WIRE_PROTOCOL_VERSION, 5);
        assert_ne!(WIRE_SCHEMA_HASH, 0x1895_2364);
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
            expected[2] = 0x01; // Some
            expected[3] = dom_disc;
            expected[4] = 0x00; // ParamLoadStatus::Loaded
            expected[5] = 0x03; // McuFailsafe
            expected[6] = 0x00; // disarmed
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
                quat_wxyz: [1.0, 0.0, 0.0, 0.0],
                imu: ImuTelemetry::Unavailable,
                imu_fault_count: 0,
                loop_dt_us: 1,
                max_loop_dt_us: 2,
                failsafe_count: 0,
                crc_error_count: 0,
                schema_mismatch_count: 0,
            });
            let mut expected = [0u8; 29];
            expected[0] = 0x00;
            expected[1] = 42;
            expected[2] = 0x00; // Option::None
            expected[3] = status_disc;
            expected[4] = 0x03; // McuFailsafe
            expected[5] = 0x00; // disarmed
            expected[6..10].copy_from_slice(&1.0f32.to_le_bytes());
            expected[22] = 0x00; // ImuTelemetry::Unavailable
            expected[24] = 0x01; // loop_dt_us
            expected[25] = 0x02; // max_loop_dt_us

            let wire = encode_mcu_frame(&frame, &mut buf).unwrap();
            assert!(wire.len() <= MAX_WIRE_FRAME_LEN);
            assert!(!wire[..wire.len() - 1].contains(&0x00));
            assert_matches_oracle_wire(wire, WireDirection::McuToCompanion, &expected);
            assert_eq!(decode_mcu_frame(wire), Ok(frame));
        }

        // Wire v3 and Wire v4 frames (even with valid CRC-32C) fail pre-deserialize as UnsupportedVersion.
        for (legacy_ver, legacy_hash) in [(3u8, 0x0181_faa8u32), (4u8, 0x1895_2364u32)] {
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
        // and streaming McuFrameDecoder (CRC-valid Wire v4 raw payloads).
        let base_telem = McuTelemetry {
            uptime_us: 42,
            domain: None,
            param_status: ParamLoadStatus::Loaded,
            active_authority: ControlAuthority::McuFailsafe,
            armed: false,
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
        let mut loaded_none_payload = [0u8; 29];
        loaded_none_payload[0] = 0x00; // McuFrame::Telemetry
        loaded_none_payload[1] = 42;
        loaded_none_payload[2] = 0x00; // Option::None
        loaded_none_payload[3] = 0x00; // ParamLoadStatus::Loaded
        loaded_none_payload[4] = 0x03; // McuFailsafe
        loaded_none_payload[6..10].copy_from_slice(&1.0f32.to_le_bytes());
        loaded_none_payload[24] = 0x01;
        loaded_none_payload[25] = 0x02;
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

                let mut bad_payload = [0u8; 30];
                bad_payload[0] = 0x00; // McuFrame::Telemetry
                bad_payload[1] = 42;
                bad_payload[2] = 0x01; // Option::Some
                bad_payload[3] = dom_disc;
                bad_payload[4] = status_disc;
                bad_payload[5] = 0x03; // McuFailsafe
                bad_payload[7..11].copy_from_slice(&1.0f32.to_le_bytes());
                bad_payload[25] = 0x01;
                bad_payload[26] = 0x02;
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
}
