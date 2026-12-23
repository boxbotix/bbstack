// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::HashMap;
use std::time::Duration;

use bblink::daemon::{
    GroundDaemonConfig, MonotonicClock, RfPeerConfig, VehicleDaemonConfig, bind_unix_0600,
    connect_ipc_client, read_ipc_frame, server_handshake, start_ground_daemon,
    start_vehicle_daemon, write_ipc_frame,
};
use bblink::ipc::{
    CH_CONTROL, CH_UXS, CTRL_CMD_REJECT, CTRL_LINK_STATE, CmdRejectReason, FLAG_NONE,
    IPC_HEADER_LEN, IPC_VERSION, IpcFrame, IpcFrameError, IpcLinkTier, IpcRole, RedactedSigningKey,
    SupervisoryCommand, UXS_SUPERVISORY_CMD, UXS_TELEMETRY, UXS_TELEOP_VELOCITY,
    VEL_FRAME_BODY_NED, VEL_FRAME_LOCAL_NED, ZERO_DEST_HASH, decode_ipc_frame, encode_ipc_frame,
    sign_client_auth, sign_server_challenge, verify_client_auth, verify_server_challenge,
};
use bblink::rf::{
    PeerClockBound, RF_MAX_INNER_LEN, RF_OUTER_OVERHEAD, RfEnvelopeError, RfPeerSession,
    TrafficClass, UxsRfMsg, decode_rf_envelope, encode_rf_envelope,
};
use bblink::scheduler::{GroundScheduler, RouteTable, ScheduledRfTx, VehicleRoute};
use bbwire::VehicleDomain;

static UDP_BIND_LOCK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

fn is_addr_in_use_err(msg: &str) -> bool {
    msg.contains("Address already in use") || msg.contains("AddrInUse")
}

async fn start_ground_and_vehicle_with_retry(
    mut make_ground: impl FnMut(std::net::SocketAddr) -> GroundDaemonConfig,
    mut make_vehicle: impl FnMut(std::net::SocketAddr, std::net::SocketAddr) -> VehicleDaemonConfig,
) -> (
    bblink::daemon::GroundDaemonHandle,
    bblink::daemon::VehicleDaemonHandle,
) {
    for attempt in 0..16 {
        let _guard = UDP_BIND_LOCK.lock().await;
        let v_probe = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
        let v_addr = v_probe.local_addr().unwrap();
        drop(v_probe);

        let mut g_cfg = make_ground(v_addr);
        g_cfg.udp_bind = "127.0.0.1:0".parse().unwrap();
        let ground = match start_ground_daemon(g_cfg).await {
            Ok(g) => g,
            Err(e) if is_addr_in_use_err(&e) && attempt < 15 => continue,
            Err(e) => panic!("ground start failed: {e}"),
        };
        let v_cfg = make_vehicle(v_addr, ground.udp_addr());
        match start_vehicle_daemon(v_cfg).await {
            Ok(vehicle) => return (ground, vehicle),
            Err(e) if is_addr_in_use_err(&e) && attempt < 15 => {
                ground.stop().await;
                continue;
            }
            Err(e) => {
                ground.stop().await;
                panic!("vehicle start failed: {e}");
            }
        }
    }
    unreachable!("exhausted UDP bind retries")
}

fn key_from_byte(seed: u8) -> RedactedSigningKey {
    RedactedSigningKey::from_bytes(&[seed; 32])
}

fn make_mavlink_heartbeat(sysid: u8) -> Vec<u8> {
    use bbnav::mavlink::VehicleHeartbeat;
    use bbnav::{
        CompanionModeKind, CustomMode, HealthFlags, LinkTier, MAV_COMP_ID_AUTOPILOT1,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MavlinkFrame, MavlinkMessage, encode_frame,
        encode_vehicle_heartbeat,
    };
    use bbwire::ControlAuthority;

    let hb = encode_vehicle_heartbeat(VehicleHeartbeat {
        armed: false,
        base_mode: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        system_status: 3,
        mavlink_version: 3,
        custom: CustomMode {
            link_tier: LinkTier::MeshHighRate,
            health_flags: HealthFlags {
                clock_sync_locked: true,
                teleop_deadman_clamped: false,
                crsf_link_healthy: false,
                companion_trunk_healthy: true,
            },
            domain: VehicleDomain::Biped,
            companion_mode: CompanionModeKind::Disarmed,
            control_authority: ControlAuthority::CompanionAutonomous,
        },
    });
    encode_frame(&MavlinkFrame {
        sequence: 1,
        system_id: sysid,
        component_id: MAV_COMP_ID_AUTOPILOT1,
        message: MavlinkMessage::Heartbeat(hb),
    })
    .unwrap()
}

// spec: bblink-ipc / Normative IPC wire table — Control handshake (ch=0xFF, 0x01..0x04)
// spec: bblink-ipc / Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
// spec: bblink-ipc / Normative IPC wire table — UxsTelemetry and TeleopVelocity (ch=0x00)
#[test]
fn ipc_wire_table_golden_layouts_and_structural_errors() {
    // Independent literal wire assertions: 6-byte LE header + exact payload widths.
    let hello = IpcFrame::Hello {
        client_pubkey: [0x11; 32],
        client_nonce: [0x22; 32],
    };
    let hello_bytes = encode_ipc_frame(&hello).unwrap();
    assert_eq!(hello_bytes.len(), IPC_HEADER_LEN + 64);
    assert_eq!(
        &hello_bytes[0..6],
        &[IPC_VERSION, CH_CONTROL, 0x01, 0x00, 64, 0]
    );
    assert_eq!(
        decode_ipc_frame(IpcRole::GroundServer, &hello_bytes).unwrap(),
        hello
    );
    assert!(matches!(
        decode_ipc_frame(IpcRole::GroundClient, &hello_bytes),
        Err(IpcFrameError::WrongDirection { .. })
    ));

    // 17 B LinkState: dest_hash[16] (nonzero) + link_tier in {2, 0xFF}.
    let ls = IpcFrame::LinkState {
        dest_hash: [0xAB; 16],
        link_tier: IpcLinkTier::MeshHighRate,
    };
    let ls_bytes = encode_ipc_frame(&ls).unwrap();
    assert_eq!(ls_bytes.len(), IPC_HEADER_LEN + 17);
    assert_eq!(
        &ls_bytes[0..6],
        &[1, CH_CONTROL, CTRL_LINK_STATE, FLAG_NONE, 17, 0]
    );
    assert_eq!(&ls_bytes[6..22], &[0xAB; 16]);
    assert_eq!(ls_bytes[22], 2);
    // Vehicle bblink -> bbnav LinkState direction allowed; bbnav -> vehicle bblink forbidden.
    assert_eq!(
        decode_ipc_frame(IpcRole::VehicleClient, &ls_bytes).unwrap(),
        ls
    );
    assert!(matches!(
        decode_ipc_frame(IpcRole::VehicleServer, &ls_bytes),
        Err(IpcFrameError::WrongDirection { .. })
    ));

    let ls_unavail = IpcFrame::LinkState {
        dest_hash: [0xCD; 16],
        link_tier: IpcLinkTier::Unavailable,
    };
    let ls_u_bytes = encode_ipc_frame(&ls_unavail).unwrap();
    assert_eq!(ls_u_bytes.len(), IPC_HEADER_LEN + 17);
    assert_eq!(ls_u_bytes[22], 0xFF);
    assert_eq!(
        decode_ipc_frame(IpcRole::GroundClient, &ls_u_bytes).unwrap(),
        ls_unavail
    );

    // Zero dest_hash and retired link_tier = 3 are rejected on encode/decode.
    assert!(matches!(
        encode_ipc_frame(&IpcFrame::LinkState {
            dest_hash: ZERO_DEST_HASH,
            link_tier: IpcLinkTier::MeshHighRate,
        }),
        Err(IpcFrameError::InvalidFieldValue("dest_hash"))
    ));
    let mut bad_zero_ls = ls_bytes.clone();
    bad_zero_ls[6..22].fill(0);
    assert!(matches!(
        decode_ipc_frame(IpcRole::GroundClient, &bad_zero_ls),
        Err(IpcFrameError::InvalidFieldValue("dest_hash"))
    ));
    let mut bad_tier_ls = ls_bytes.clone();
    bad_tier_ls[22] = 3;
    assert!(matches!(
        decode_ipc_frame(IpcRole::GroundClient, &bad_tier_ls),
        Err(IpcFrameError::InvalidFieldValue("link_tier"))
    ));

    // CmdReject: ground bblink->bbops and vehicle bbnav->bblink allowed; reverse forbidden.
    let rej = IpcFrame::CmdReject {
        sysid: 1,
        rejected_type: UXS_SUPERVISORY_CMD,
        rejected_cmd: 0x0A,
        reason: CmdRejectReason::InvalidFields,
    };
    let rej_bytes = encode_ipc_frame(&rej).unwrap();
    assert_eq!(
        rej_bytes,
        vec![
            1,
            CH_CONTROL,
            CTRL_CMD_REJECT,
            0,
            4,
            0,
            0x01,
            0x03,
            0x0A,
            0x03
        ]
    );
    assert_eq!(
        decode_ipc_frame(IpcRole::GroundClient, &rej_bytes).unwrap(),
        rej
    );
    assert_eq!(
        decode_ipc_frame(IpcRole::VehicleServer, &rej_bytes).unwrap(),
        rej
    );
    assert!(matches!(
        decode_ipc_frame(IpcRole::VehicleClient, &rej_bytes),
        Err(IpcFrameError::WrongDirection { .. })
    ));

    // Structural errors: bad version, retired ch=0x01, nonzero flags, payload > 281.
    let mut bad_ver = ls_bytes.clone();
    bad_ver[0] = 2;
    assert!(matches!(
        decode_ipc_frame(IpcRole::GroundClient, &bad_ver),
        Err(IpcFrameError::UnsupportedVersion(2))
    ));
    let retired_ch = [1, 0x01, 0x01, FLAG_NONE, 20, 0];
    assert!(matches!(
        bblink::ipc::decode_header(&retired_ch),
        Err(IpcFrameError::UnknownChannel(0x01))
    ));
    let mut bad_flags = ls_bytes.clone();
    bad_flags[3] = 0x01;
    assert!(matches!(
        decode_ipc_frame(IpcRole::GroundClient, &bad_flags),
        Err(IpcFrameError::InvalidFlags { .. })
    ));
    let mut too_big = [1, CH_UXS, UXS_TELEMETRY, FLAG_NONE, 0x1A, 0x01]; // 282
    assert!(matches!(
        bblink::ipc::decode_header(&too_big),
        Err(IpcFrameError::PayloadTooLarge(282))
    ));
    too_big[4] = 0x19; // 281 exact cap
    assert!(bblink::ipc::decode_header(&too_big).is_ok());

    // UxsTelemetry & TeleopVelocity widths.
    let hb = make_mavlink_heartbeat(1);
    let uxs = IpcFrame::UxsTelemetry {
        sysid: 1,
        mavlink_frame: hb.clone(),
    };
    let uxs_bytes = encode_ipc_frame(&uxs).unwrap();
    assert_eq!(uxs_bytes.len(), IPC_HEADER_LEN + 1 + hb.len());
    assert_eq!(uxs_bytes[1], CH_UXS);
    assert_eq!(uxs_bytes[2], UXS_TELEMETRY);
    assert_eq!(
        decode_ipc_frame(IpcRole::VehicleServer, &uxs_bytes).unwrap(),
        uxs
    );
    assert_eq!(
        decode_ipc_frame(IpcRole::GroundClient, &uxs_bytes).unwrap(),
        uxs
    );

    let vel = IpcFrame::TeleopVelocity {
        sysid: 1,
        created_mono_us: 1_000,
        deadline_mono_us: 301_000,
        frame: VEL_FRAME_BODY_NED,
        vx_m_s: 0.5,
        vy_m_s: -0.25,
        vz_m_s: 0.0,
        yaw_rate_rad_s: 0.1,
    };
    let vel_bytes = encode_ipc_frame(&vel).unwrap();
    assert_eq!(vel_bytes.len(), IPC_HEADER_LEN + 34);
    assert_eq!(
        decode_ipc_frame(IpcRole::VehicleClient, &vel_bytes).unwrap(),
        vel
    );

    // Exhaustive MAVLink v2 framing, CRC-16/MCRF4XX, and 0xB1 subset checks in validate_uxs_mavlink_v2.
    assert!(bblink::ipc::validate_uxs_mavlink_v2(&hb, 1));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb, 0));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb, 255));
    let mut sysid0 = hb.clone();
    sysid0[5] = 0;
    let crc0 = bbnav::mavlink::crc16_mcrf4xx(&sysid0[1..sysid0.len() - 2], 50);
    let len0 = sysid0.len();
    sysid0[len0 - 2..].copy_from_slice(&crc0.to_le_bytes());
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&sysid0, 0));
    let mut sysid255 = hb.clone();
    sysid255[5] = 255;
    let crc255 = bbnav::mavlink::crc16_mcrf4xx(&sysid255[1..sysid255.len() - 2], 50);
    let len255 = sysid255.len();
    sysid255[len255 - 2..].copy_from_slice(&crc255.to_le_bytes());
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&sysid255, 255));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb, 2));

    // Genuine signed MAVLink v2 (incompat_flags = 0x01 adds 13-byte signature, valid CRC).
    let mut signed_hb = hb.clone();
    signed_hb[2] = 0x01;
    let crc_pos = signed_hb.len() - 2;
    let scrc = bbnav::mavlink::crc16_mcrf4xx(&signed_hb[1..crc_pos], 50);
    signed_hb[crc_pos..].copy_from_slice(&scrc.to_le_bytes());
    signed_hb.extend_from_slice(&[0x5Au8; 13]);
    assert!(bblink::ipc::validate_uxs_mavlink_v2(&signed_hb, 1));

    // Unsupported incompat flag.
    let mut bad_incompat = signed_hb.clone();
    bad_incompat[2] = 0x02;
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&bad_incompat, 1));
    // Wrong magic.
    let mut bad_magic = hb.clone();
    bad_magic[0] = 0xFE;
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&bad_magic, 1));
    // Truncated / length mismatch / too short / oversize payload for msg_id=0 (> 9 B).
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb[..11], 1));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb[..12], 1));
    let mut extra = hb.clone();
    extra.push(0);
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&extra, 1));
    let mut oversize_hb = vec![0u8; 12 + 10];
    oversize_hb[0] = 0xFD;
    oversize_hb[1] = 10;
    oversize_hb[5] = 1;
    oversize_hb[6] = 1;
    let ocrc = bbnav::mavlink::crc16_mcrf4xx(&oversize_hb[1..20], 50);
    oversize_hb[20..22].copy_from_slice(&ocrc.to_le_bytes());
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&oversize_hb, 1));
    let mut over_max = vec![0u8; 281];
    over_max[0] = 0xFD;
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&over_max, 1));

    // Exhaustive validate_header_for_role_phase checks across all 5 phases and 4 roles.
    use bblink::ipc::{IpcHeader, IpcPhase, validate_header_for_role_phase};
    let hdr = |ch, ty, len| IpcHeader {
        version: IPC_VERSION,
        channel: ch,
        msg_type: ty,
        flags: FLAG_NONE,
        payload_len: len,
    };
    // AwaitHello: servers only, (0xFF, 0x01, 64).
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitHello,
            hdr(CH_CONTROL, 0x01, 64)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleServer,
            IpcPhase::AwaitHello,
            hdr(CH_CONTROL, 0x01, 64)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitHello,
            hdr(CH_CONTROL, 0x01, 64)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitHello,
            hdr(CH_UXS, 0x01, 64)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitHello,
            hdr(CH_CONTROL, 0x02, 64)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitHello,
            hdr(CH_CONTROL, 0x01, 63)
        )
        .is_err()
    );
    // AwaitChallenge: clients only, (0xFF, 0x02, 128).
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitChallenge,
            hdr(CH_CONTROL, 0x02, 128)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleClient,
            IpcPhase::AwaitChallenge,
            hdr(CH_CONTROL, 0x02, 128)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitChallenge,
            hdr(CH_CONTROL, 0x02, 128)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitChallenge,
            hdr(CH_UXS, 0x02, 128)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitChallenge,
            hdr(CH_CONTROL, 0x03, 128)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitChallenge,
            hdr(CH_CONTROL, 0x02, 127)
        )
        .is_err()
    );
    // AwaitAuth: servers only, (0xFF, 0x03, 64).
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitAuth,
            hdr(CH_CONTROL, 0x03, 64)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleServer,
            IpcPhase::AwaitAuth,
            hdr(CH_CONTROL, 0x03, 64)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitAuth,
            hdr(CH_CONTROL, 0x03, 64)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitAuth,
            hdr(CH_UXS, 0x03, 64)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitAuth,
            hdr(CH_CONTROL, 0x04, 64)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::AwaitAuth,
            hdr(CH_CONTROL, 0x03, 65)
        )
        .is_err()
    );
    // AwaitReady: clients only, (0xFF, 0x04, 0).
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitReady,
            hdr(CH_CONTROL, 0x04, 0)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleClient,
            IpcPhase::AwaitReady,
            hdr(CH_CONTROL, 0x04, 0)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleServer,
            IpcPhase::AwaitReady,
            hdr(CH_CONTROL, 0x04, 0)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitReady,
            hdr(CH_UXS, 0x04, 0)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitReady,
            hdr(CH_CONTROL, 0x05, 0)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::AwaitReady,
            hdr(CH_CONTROL, 0x04, 1)
        )
        .is_err()
    );
    // Established: exact role/channel/type/length table.
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::Established,
            hdr(CH_UXS, UXS_TELEOP_VELOCITY, 34)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::Established,
            hdr(CH_UXS, UXS_TELEOP_VELOCITY, 33)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleClient,
            IpcPhase::Established,
            hdr(CH_UXS, UXS_SUPERVISORY_CMD, 22)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleClient,
            IpcPhase::Established,
            hdr(CH_UXS, UXS_SUPERVISORY_CMD, 21)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::Established,
            hdr(CH_CONTROL, CTRL_LINK_STATE, 17)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::Established,
            hdr(CH_CONTROL, CTRL_LINK_STATE, 16)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleServer,
            IpcPhase::Established,
            hdr(CH_CONTROL, CTRL_CMD_REJECT, 4)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleServer,
            IpcPhase::Established,
            hdr(CH_CONTROL, CTRL_CMD_REJECT, 3)
        )
        .is_err()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::GroundClient,
            IpcPhase::Established,
            hdr(CH_UXS, UXS_TELEMETRY, 13)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleServer,
            IpcPhase::Established,
            hdr(CH_UXS, UXS_TELEMETRY, 281)
        )
        .is_ok()
    );
    assert!(
        validate_header_for_role_phase(
            IpcRole::VehicleServer,
            IpcPhase::Established,
            hdr(CH_UXS, UXS_TELEMETRY, 12)
        )
        .is_err()
    );
    assert!(matches!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::Established,
            hdr(CH_CONTROL, 0x01, 64),
        ),
        Err(IpcFrameError::WrongDirection { .. })
    ));
    assert!(matches!(
        validate_header_for_role_phase(
            IpcRole::GroundServer,
            IpcPhase::Established,
            hdr(CH_UXS, 0x99, 10),
        ),
        Err(IpcFrameError::UnknownMsgType { .. })
    ));
}

// spec: bblink-ipc / Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
// spec: bblink-ipc / Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)
// spec: bblink-ipc / Single-slot stop cancellation and observable CmdReject refusal
// spec: bblink-ipc / Individually unique static vehicle routes
// spec: bblink-ipc / Creation-time monotonic deadlines and total RF lifetime conversion
// spec: bblink-ipc / Full per-vehicle initial LinkState snapshot
#[test]
fn scheduler_literal_cmd_rejects_domain_gating_stop_cancellation_and_deadlines() {
    // Route uniqueness fails closed.
    let dup_sysid = RouteTable::new(&[
        VehicleRoute {
            sysid: 1,
            dest_hash: [1; 16],
            domain: VehicleDomain::Rover,
        },
        VehicleRoute {
            sysid: 1,
            dest_hash: [2; 16],
            domain: VehicleDomain::Biped,
        },
    ]);
    assert!(dup_sysid.is_err());
    let zero_route = RouteTable::new(&[VehicleRoute {
        sysid: 1,
        dest_hash: ZERO_DEST_HASH,
        domain: VehicleDomain::Rover,
    }]);
    assert!(zero_route.is_err());

    let routes = RouteTable::new(&[
        VehicleRoute {
            sysid: 1,
            dest_hash: [0x11; 16],
            domain: VehicleDomain::Rover,
        },
        VehicleRoute {
            sysid: 2,
            dest_hash: [0x22; 16],
            domain: VehicleDomain::Biped,
        },
    ])
    .unwrap();
    let mut init_tiers = HashMap::new();
    init_tiers.insert(1, IpcLinkTier::MeshHighRate);
    init_tiers.insert(2, IpcLinkTier::MeshHighRate);
    let mut sched = GroundScheduler::new(routes, &init_tiers, 1_000);

    // Initial snapshot ordering: per-vehicle ascending by sysid (no [0;16] COP key).
    let snap = sched.initial_link_state_snapshot();
    assert_eq!(snap.len(), 2);
    assert!(matches!(
        snap[0],
        IpcFrame::LinkState {
            dest_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        } if dest_hash == [0x11; 16]
    ));
    assert!(matches!(
        snap[1],
        IpcFrame::LinkState {
            dest_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        } if dest_hash == [0x22; 16]
    ));

    // Exact normative literal 4-byte CmdReject payloads from bblink-ipc/spec.md:
    let extract_payload = |frame: Box<IpcFrame>| -> [u8; 4] {
        let bytes = encode_ipc_frame(&frame).unwrap();
        bytes[IPC_HEADER_LEN..IPC_HEADER_LEN + 4]
            .try_into()
            .unwrap()
    };
    let cases = [
        (
            sched.enqueue_supervisory(1, 2_000, 1_002_000, 0, 0.0, 2_000),
            [0x01, 0x03, 0x00, 0x03],
        ),
        (
            sched.enqueue_supervisory(1, 2_000, 1_002_000, 10, 0.0, 2_000),
            [0x01, 0x03, 0x0A, 0x03],
        ),
        (
            sched.enqueue_supervisory(1, 2_000, 1_002_000, 255, 0.0, 2_000),
            [0x01, 0x03, 0xFF, 0x03],
        ),
        (
            // Legged Stand (7) rejected on Rover (sysid=1) with reason=3.
            sched.enqueue_supervisory(1, 2_000, 1_002_000, 7, 0.0, 2_000),
            [0x01, 0x03, 0x07, 0x03],
        ),
        (
            sched.enqueue_supervisory(1, 2_000, 1_002_000, 1, 1.0, 2_000),
            [0x01, 0x03, 0x01, 0x03],
        ),
        (
            sched.enqueue_velocity(
                1,
                2_000,
                302_000,
                VEL_FRAME_LOCAL_NED,
                f32::NAN,
                0.0,
                0.0,
                0.0,
                2_000,
            ),
            [0x01, 0x02, 0x00, 0x03],
        ),
        (
            sched.enqueue_supervisory(0, 2_000, 1_002_000, 10, 0.0, 2_000),
            [0x00, 0x03, 0x0A, 0x06],
        ),
    ];
    for (res, expected) in cases {
        let rej = res.unwrap_err();
        assert_eq!(extract_payload(rej), expected);
    }

    // Valid Hold accepted right after on sysid=1.
    assert!(
        sched
            .enqueue_supervisory(1, 2_000, 1_002_000, 3, 0.0, 2_000)
            .is_ok()
    );

    // Rigid commands 4..=6 rejected on Biped (sysid=2); legged 7..=9 accepted on Biped.
    for rigid_cmd in [4u8, 5, 6] {
        let param = if rigid_cmd == 6 { 1.0 } else { 0.0 };
        let err = sched
            .enqueue_supervisory(2, 2_000, 1_002_000, rigid_cmd, param, 2_000)
            .unwrap_err();
        assert_eq!(extract_payload(err), [0x02, 0x03, rigid_cmd, 0x03]);
    }

    // Stop cancellation hierarchy on Biped:
    // Arm -> Walk rejected (SlotFull=1); CrouchSafe cancels Arm; Hold behind CrouchSafe rejected (PendingStop=2);
    // Disarm replaces CrouchSafe; CrouchSafe behind Disarm rejected (PendingStop=2).
    assert!(
        sched
            .enqueue_supervisory(2, 2_000, 1_002_000, 1, 0.0, 2_000)
            .is_ok()
    );
    let walk_err = sched
        .enqueue_supervisory(2, 2_100, 1_002_100, 8, 0.0, 2_100)
        .unwrap_err();
    assert_eq!(extract_payload(walk_err), [0x02, 0x03, 0x08, 0x01]);
    assert!(
        sched
            .enqueue_supervisory(2, 2_200, 1_002_200, 9, 0.0, 2_200)
            .is_ok()
    );
    let hold_err = sched
        .enqueue_supervisory(2, 2_300, 1_002_300, 3, 0.0, 2_300)
        .unwrap_err();
    assert_eq!(extract_payload(hold_err), [0x02, 0x03, 0x03, 0x02]);
    assert!(
        sched
            .enqueue_supervisory(2, 2_400, 1_002_400, 2, 0.0, 2_400)
            .is_ok()
    );
    let cs_err = sched
        .enqueue_supervisory(2, 2_500, 1_002_500, 9, 0.0, 2_500)
        .unwrap_err();
    assert_eq!(extract_payload(cs_err), [0x02, 0x03, 0x09, 0x02]);

    // Total deadline flooring: 999 us remaining floors to 0 and drops; 1000 us encodes remaining_ttl_ms=1.
    let tx1 = sched.pop_next_tx(1_001_000).unwrap();
    assert!(
        matches!(tx1, ScheduledRfTx::UxsSupervisory { sysid: 1, payload, .. } if u16::from_le_bytes([payload[1], payload[2]]) == 1)
    );
    // Pop sysid=2 Disarm at 1_001_401 -> 999 us left -> floored to 0 -> dropped!
    assert!(sched.pop_next_tx(1_001_401).is_none());

    // Ground Walk transition invalidates queued pre-entry velocity across Walk -> Stand -> Walk!
    assert!(
        sched
            .enqueue_supervisory(2, 10_000, 1_010_000, 8, 0.0, 10_000)
            .is_ok()
    );
    let _ = sched.pop_next_tx(10_000);
    assert!(
        sched
            .enqueue_velocity(
                2,
                10_500,
                310_500,
                VEL_FRAME_BODY_NED,
                0.6,
                0.0,
                0.0,
                0.0,
                10_500
            )
            .is_ok()
    );
    // Stand at 11_000 clears queued old velocity.
    assert!(
        sched
            .enqueue_supervisory(2, 11_000, 1_011_000, 7, 0.0, 11_000)
            .is_ok()
    );
    let _ = sched.pop_next_tx(11_000);
    // Re-enter Walk at 12_000.
    assert!(
        sched
            .enqueue_supervisory(2, 12_000, 1_012_000, 8, 0.0, 12_000)
            .is_ok()
    );
    let _ = sched.pop_next_tx(12_000);
    // Old velocity created at 10_500 (< 12_000) is rejected even though deadline 310_500 > 12_100!
    let stale_vel_err = sched
        .enqueue_velocity(
            2,
            10_500,
            310_500,
            VEL_FRAME_BODY_NED,
            0.6,
            0.0,
            0.0,
            0.0,
            12_100,
        )
        .unwrap_err();
    assert_eq!(extract_payload(stale_vel_err), [0x02, 0x02, 0x00, 0x04]);
    // Fresh velocity created at 12_100 succeeds.
    assert!(
        sched
            .enqueue_velocity(
                2,
                12_100,
                312_100,
                VEL_FRAME_BODY_NED,
                0.4,
                0.0,
                0.0,
                0.0,
                12_100
            )
            .is_ok()
    );

    // Dropping sysid=1 to Unavailable emits single delta LinkState and rejects velocity with reason=5.
    let delta = sched.set_vehicle_tier(1, IpcLinkTier::Unavailable, 15_000);
    assert_eq!(
        delta,
        Some(IpcFrame::LinkState {
            dest_hash: [0x11; 16],
            link_tier: IpcLinkTier::Unavailable,
        })
    );
    assert_eq!(
        sched.set_vehicle_tier(1, IpcLinkTier::Unavailable, 16_000),
        None
    );
    let unavail_err = sched
        .enqueue_velocity(
            1,
            16_000,
            316_000,
            VEL_FRAME_LOCAL_NED,
            1.0,
            0.0,
            0.0,
            0.0,
            16_000,
        )
        .unwrap_err();
    assert_eq!(extract_payload(unavail_err), [0x01, 0x02, 0x00, 0x05]);
    // Recovery to MeshHighRate discards velocity created before recovery!
    assert!(
        sched
            .set_vehicle_tier(1, IpcLinkTier::MeshHighRate, 20_000)
            .is_some()
    );
    let pre_rec_err = sched
        .enqueue_velocity(
            1,
            19_000,
            319_000,
            VEL_FRAME_LOCAL_NED,
            1.0,
            0.0,
            0.0,
            0.0,
            20_500,
        )
        .unwrap_err();
    assert_eq!(extract_payload(pre_rec_err), [0x01, 0x02, 0x00, 0x04]);
}

// spec: bblink-ipc / Authenticated IP/UDP C2 transport ownership in bblink
// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
#[test]
fn rf_envelope_ip_udp_cap_responder_nonce_session_and_causal_clock_bounds() {
    let g_key = key_from_byte(0x11);
    let v_key = key_from_byte(0x22);
    let g_hash = [0xA1; 16];
    let v_hash = [0xB2; 16];

    let mut ground = RfPeerSession::new(g_hash, v_hash);
    let mut vehicle = RfPeerSession::new(v_hash, g_hash);

    // 3-way handshake using fresh nonzero responder nonce directly as session_id.
    let hello = vehicle.start_handshake_with_nonce(0x1001, 1_000);
    let hello_wire = encode_rf_envelope(v_key.inner(), &hello).unwrap();
    let hello_dec = decode_rf_envelope(&hello_wire, |_| Some(v_key.verifying_key_bytes())).unwrap();
    let ack_out = ground
        .handle_link_ctrl(&hello_dec, 5_000, Some(0x9999))
        .unwrap();
    assert!(!ack_out.session_committed);
    assert_eq!(ground.active_session_id(), None);
    let ack = ack_out.reply.unwrap();
    assert_eq!(ack.session_id, 0x9999);

    let confirm_out = vehicle.handle_link_ctrl(&ack, 1_500, None).unwrap();
    assert!(confirm_out.session_committed);
    assert_eq!(vehicle.active_session_id(), Some(0x9999));
    let confirm = confirm_out.reply.unwrap();

    let commit_out = ground.handle_link_ctrl(&confirm, 5_500, None).unwrap();
    assert!(commit_out.session_committed);
    assert_eq!(ground.active_session_id(), Some(0x9999));

    // Advance sequence and verify duplicate Confirm NEVER resets sequence or clock state!
    let ping1 = vehicle.build_link_ping(2_000).unwrap();
    let pong1_out = ground.handle_link_ctrl(&ping1, 6_000, None).unwrap();
    assert_eq!(ground.last_rx_seq(), 1);
    let pong1 = pong1_out.reply.unwrap();
    let pong_res = vehicle.handle_link_ctrl(&pong1, 2_500, None).unwrap();
    assert!(pong_res.clock_updated);
    assert_eq!(vehicle.last_rx_seq(), 1);

    // Duplicate Confirm must be ignored without resetting ground.last_rx_seq or clock!
    let dup_confirm = ground.handle_link_ctrl(&confirm, 7_000, None).unwrap();
    assert!(!dup_confirm.session_committed);
    assert_eq!(ground.last_rx_seq(), 1);

    // Replayed SessionHello NEVER replaces active_session_id by itself!
    let replay_hello = ground
        .handle_link_ctrl(&hello_dec, 8_000, Some(0x7777))
        .unwrap();
    assert!(!replay_hello.session_committed);
    assert_eq!(ground.active_session_id(), Some(0x9999));
    assert_eq!(ground.last_rx_seq(), 1);

    // Plain IP/UDP inner cap: 383 B fits in one unfragmented datagram (507 B); 384 B rejected!
    let max_env = ground
        .build_active_envelope(TrafficClass::UxsC2, 9_900, vec![0x5A; RF_MAX_INNER_LEN])
        .unwrap();
    let max_wire = encode_rf_envelope(g_key.inner(), &max_env).unwrap();
    assert_eq!(max_wire.len(), RF_OUTER_OVERHEAD + RF_MAX_INNER_LEN);
    let over_env = ground
        .build_active_envelope(TrafficClass::UxsC2, 9_950, vec![0x5A; RF_MAX_INNER_LEN + 1])
        .unwrap();
    assert_eq!(
        encode_rf_envelope(g_key.inner(), &over_env),
        Err(RfEnvelopeError::InnerTooLarge(RF_MAX_INNER_LEN + 1))
    );

    // UxsC2 velocity dispatches cleanly; retired traffic_class=0x01 and tampered class fail BEFORE decoding!
    let mut vel_inner = [0u8; 20];
    vel_inner[0] = UXS_TELEOP_VELOCITY;
    vel_inner[1..3].copy_from_slice(&200u16.to_le_bytes());
    vel_inner[3] = VEL_FRAME_BODY_NED;
    let vel_env = ground
        .build_active_envelope(TrafficClass::UxsC2, 10_000, vel_inner.to_vec())
        .unwrap();
    assert_eq!(vel_env.inner_payload[0], 0x02);

    let vel_wire = encode_rf_envelope(g_key.inner(), &vel_env).unwrap();
    assert_eq!(vel_wire.len(), RF_OUTER_OVERHEAD + 20);

    let vel_rx = decode_rf_envelope(&vel_wire, |_| Some(g_key.verifying_key_bytes())).unwrap();
    assert_eq!(vel_rx.traffic_class, TrafficClass::UxsC2);
    assert!(vehicle.accept_data_envelope(&vel_rx));
    assert!(matches!(
        UxsRfMsg::decode(&vel_rx.inner_payload),
        Ok(UxsRfMsg::TeleopVelocity {
            remaining_ttl_ms: 200,
            ..
        })
    ));

    // Retired traffic_class=0x01 rejected as UnknownTrafficClass before decode; tampered LinkCtrl fails Ed25519!
    let mut retired_class = vel_wire.clone();
    retired_class[1] = 0x01;
    assert_eq!(
        decode_rf_envelope(&retired_class, |_| Some(g_key.verifying_key_bytes())),
        Err(RfEnvelopeError::UnknownTrafficClass(0x01))
    );
    let mut tampered = vel_wire.clone();
    tampered[1] = TrafficClass::LinkCtrl as u8;
    assert_eq!(
        decode_rf_envelope(&tampered, |_| Some(g_key.verifying_key_bytes())),
        Err(RfEnvelopeError::BadSignature)
    );

    // Wrong sender_dest_hash or wrong target_dest_hash fails accept_data_envelope independently.
    let mut bad_sender = vel_rx.clone();
    bad_sender.seq = 100;
    bad_sender.sender_dest_hash = [0xEE; 16];
    assert!(!vehicle.accept_data_envelope(&bad_sender));
    let mut bad_target = vel_rx.clone();
    bad_target.seq = 101;
    bad_target.target_dest_hash = [0xEE; 16];
    assert!(!vehicle.accept_data_envelope(&bad_target));

    // Restart vehicle -> new session_id -> old-session packet is rejected!
    let old_env = ground
        .build_active_envelope(TrafficClass::UxsC2, 11_000, vel_inner.to_vec())
        .unwrap();
    let mut vehicle_restarted = RfPeerSession::new(v_hash, g_hash);
    let h2 = vehicle_restarted.start_handshake_with_nonce(0x2002, 500);
    let a2 = ground
        .handle_link_ctrl(&h2, 12_000, Some(0xAAAA))
        .unwrap()
        .reply
        .unwrap();
    let c2 = vehicle_restarted
        .handle_link_ctrl(&a2, 600, None)
        .unwrap()
        .reply
        .unwrap();
    assert!(
        ground
            .handle_link_ctrl(&c2, 12_100, None)
            .unwrap()
            .session_committed
    );
    assert!(!vehicle_restarted.accept_data_envelope(&old_env));

    // Exact causal ClockSync bound tests (ruling 2):
    // 1. Unlocked clock rejects timed command.
    let mut clk = PeerClockBound::default();
    assert_eq!(
        clk.bound_command_deadline_v(6_000_000, 300, 300, 1_000_000),
        None
    );

    // 2. Tight-sample (0-RTT), fast-ground (+100 ppm) 2 s Arm test at true expiry:
    // Independent host origins: vehicle t1=1_000_000, ground t2=t3=6_000_000, vehicle t4=1_000_000.
    assert!(clk.observe_sample(1_000_000, 6_000_000, 6_000_000, 1_000_000));
    // Ground sends Arm at tx_g=6_000_000 with 2000 ms TTL -> true ground deadline = 8_000_000.
    // Under +100 ppm fast ground, ground reaches 8_000_000 at vehicle time 1_000_000 + 2_000_000/1.0001 = 2_999_800.02.
    let dl_immediate = clk
        .bound_command_deadline_v(6_000_000, 2_000, 2_000, 1_000_000)
        .unwrap();
    assert!(
        dl_immediate < 2_999_800,
        "conservative deadline {dl_immediate} must precede true +100 ppm ground expiry 2_999_800"
    );
    // Exact arithmetic oracle: rem_g = 2_000_000 - 25 = 1_999_975; floor(1_999_975 * 1e6 / 1_000_100) = 1_999_775.
    assert_eq!(dl_immediate, 2_999_775);
    // Packet delayed in flight until true +100 ppm expiry (rx_v = 2_999_800): rejected at receipt!
    assert_eq!(
        clk.bound_command_deadline_v(6_000_000, 2_000, 2_000, 2_999_800),
        None
    );
    // Out-of-range TTL (0 or > max_ttl_ms) rejected even when clock is locked!
    assert_eq!(
        clk.bound_command_deadline_v(6_000_000, 0, 2_000, 1_000_000),
        None
    );
    assert_eq!(
        clk.bound_command_deadline_v(6_000_000, 2_001, 2_000, 1_000_000),
        None
    );

    // 3. Nonzero-RTT case (RTT = 20 ms: t1=1_000_000, t2=6_015_000, t3=6_015_000, t4=1_020_000):
    // sample_max = t2 - t1 = 5_015_000; packet sent at tx_g=6_050_000 with 300 ms TTL,
    // delayed 100 ms in flight (arrives rx_v=1_150_000 -> span from t1 = 150_000 -> skew=15 us):
    // g_upper_at_rx = 1_150_000 + 5_015_000 + 25 + 15 = 6_165_040;
    // rem_g = 6_350_000 - 6_165_040 = 184_960;
    // rem_v = floor(184_960 * 1_000_000 / 1_000_100) = 184_941 -> deadline = 1_334_941.
    let mut clk_rtt = PeerClockBound::default();
    assert!(clk_rtt.observe_sample(1_000_000, 6_015_000, 6_015_000, 1_020_000));
    assert_eq!(clk_rtt.last_rtt_us(), Some(20_000));
    let dl_rtt = clk_rtt
        .bound_command_deadline_v(6_050_000, 300, 300, 1_150_000)
        .unwrap();
    assert_eq!(dl_rtt, 1_334_941);
    // Delayed 300 ms in flight (rx_v=1_350_000): rejected on first delivery!
    assert_eq!(
        clk_rtt.bound_command_deadline_v(6_050_000, 300, 300, 1_350_000),
        None
    );
}

// spec: bblink-ipc / Two-sided Ed25519 identity handshake
// spec: bblink-ipc / Optional 0600 Unix stream socket and 6-byte LE header
#[tokio::test]
async fn mutual_ed25519_handshake_0600_socket_and_rejects_bad_keys() {
    let dir = std::env::temp_dir().join(format!("bblink-hs-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let sock = dir.join("ground.sock");

    let srv_key = key_from_byte(0x31);
    let cli_key = key_from_byte(0x41);
    let wrong_key = key_from_byte(0x99);

    let (listener, _owned_sock) = bind_unix_0600(&sock).unwrap();
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = std::fs::metadata(&sock).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600);
    }

    // Valid mutual handshake succeeds.
    let srv_key_clone = srv_key.clone();
    let cli_pub = cli_key.verifying_key_bytes();
    let srv_task = tokio::spawn(async move {
        let (mut s, _) = listener.accept().await.unwrap();
        server_handshake(&mut s, IpcRole::GroundServer, &srv_key_clone, &cli_pub)
            .await
            .unwrap();
        // Second connection with wrong client key must fail closed.
        let (mut s2, _) = listener.accept().await.unwrap();
        assert!(
            server_handshake(&mut s2, IpcRole::GroundServer, &srv_key_clone, &cli_pub)
                .await
                .is_err()
        );
    });

    let _ok_stream = connect_ipc_client(
        &sock,
        IpcRole::GroundClient,
        &cli_key,
        &srv_key.verifying_key_bytes(),
    )
    .await
    .unwrap();

    let bad_res = connect_ipc_client(
        &sock,
        IpcRole::GroundClient,
        &wrong_key,
        &srv_key.verifying_key_bytes(),
    )
    .await;
    assert!(bad_res.is_err());
    srv_task.await.unwrap();

    // Direct transcript signature tamper fails verification.
    let cn = [1u8; 32];
    let sn = [2u8; 32];
    let ssig = sign_server_challenge(srv_key.inner(), &cn, &sn, &cli_key.verifying_key_bytes());
    assert!(verify_server_challenge(
        &srv_key.verifying_key_bytes(),
        &srv_key.verifying_key_bytes(),
        &cn,
        &sn,
        &cli_key.verifying_key_bytes(),
        &ssig,
    ));
    let mut bad_ssig = ssig;
    bad_ssig[0] ^= 1;
    assert!(!verify_server_challenge(
        &srv_key.verifying_key_bytes(),
        &srv_key.verifying_key_bytes(),
        &cn,
        &sn,
        &cli_key.verifying_key_bytes(),
        &bad_ssig,
    ));
    let csig = sign_client_auth(cli_key.inner(), &sn, &cn, &srv_key.verifying_key_bytes());
    assert!(verify_client_auth(
        &cli_key.verifying_key_bytes(),
        &cli_key.verifying_key_bytes(),
        &sn,
        &cn,
        &srv_key.verifying_key_bytes(),
        &csig,
    ));

    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ground_to_vehicle_daemon_relay_with_independent_clocks_and_delayed_expiry() {
    let dir = std::env::temp_dir().join(format!("bblink-e2e-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let ground_sock = dir.join("ground.sock");
    let vehicle_sock = dir.join("vehicle.sock");

    let g_key = key_from_byte(0x51);
    let v_key = key_from_byte(0x61);
    let bbops_key = key_from_byte(0x71);
    let bbnav_key = key_from_byte(0x81);
    let g_hash = [0x10; 16];
    let v_hash = [0x20; 16];

    // Independent host clock origins (+77 s on ground vs +12 s on vehicle).
    let g_clock = MonotonicClock::with_offset_us(77_000_000);
    let v_clock = MonotonicClock::with_offset_us(12_000_000);

    // Pre-bind ephemeral ports cleanly by starting ground first, then vehicle.
    // Use two fixed-ephemeral probes? Better: start ground with a placeholder? Actually we can
    // start ground after getting vehicle's address? Wait: ground needs vehicle's UDP addr and
    // vehicle needs ground's UDP addr. Bind two temporary sockets to learn free ports or pass
    // vehicle addr via a quick probe. Let's bind two sockets, drop them? No, even cleaner: let's
    // pick two ephemeral ports via std::net::UdpSocket::bind("127.0.0.1:0").
    let route = VehicleRoute {
        sysid: 1,
        dest_hash: v_hash,
        domain: VehicleDomain::Biped,
    };

    let (ground, mut vehicle) = start_ground_and_vehicle_with_retry(
        |v_addr| {
            let mut init_tiers = HashMap::new();
            init_tiers.insert(1, IpcLinkTier::MeshHighRate);
            GroundDaemonConfig {
                local_dest_hash: g_hash,
                local_key: g_key.clone(),
                udp_bind: "127.0.0.1:0".parse().unwrap(),
                ground_ipc_path: Some(ground_sock.clone()),
                authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
                vehicles: vec![route],
                rf_peers: vec![RfPeerConfig {
                    dest_hash: v_hash,
                    pubkey: v_key.verifying_key_bytes(),
                    udp_addr: v_addr,
                }],
                initial_vehicle_tiers: init_tiers,
                clock: g_clock,
                test_tx_delay_ms: 0,
            }
        },
        |v_addr, g_addr| VehicleDaemonConfig {
            vehicle_route: route,
            local_key: v_key.clone(),
            udp_bind: v_addr,
            ground_peer: RfPeerConfig {
                dest_hash: g_hash,
                pubkey: g_key.verifying_key_bytes(),
                udp_addr: g_addr,
            },
            vehicle_ipc_path: Some(vehicle_sock.clone()),
            authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
            initial_link_tier: IpcLinkTier::MeshHighRate,
            clock: v_clock,
        },
    )
    .await;

    assert!(vehicle.wait_clock_locked(Duration::from_secs(2)).await);

    let mut bbops = connect_ipc_client(
        &ground_sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    let mut bbnav = connect_ipc_client(
        &vehicle_sock,
        IpcRole::VehicleClient,
        &bbnav_key,
        &v_key.verifying_key_bytes(),
    )
    .await
    .unwrap();

    // Drain initial 1-record per-vehicle 17 B LinkState snapshot on both sides.
    assert!(matches!(
        read_ipc_frame(&mut bbops, IpcRole::GroundClient)
            .await
            .unwrap(),
        IpcFrame::LinkState {
            dest_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        } if dest_hash == v_hash
    ));
    assert!(matches!(
        read_ipc_frame(&mut bbnav, IpcRole::VehicleClient)
            .await
            .unwrap(),
        IpcFrame::LinkState {
            dest_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        } if dest_hash == v_hash
    ));

    // Send Walk supervisory command from bbops -> ground -> RF -> vehicle -> bbnav.
    let g_now = g_clock.now_us();
    write_ipc_frame(
        &mut bbops,
        &IpcFrame::SupervisoryCmd {
            sysid: 1,
            created_mono_us: g_now,
            deadline_mono_us: g_now + 1_000_000,
            raw_cmd: SupervisoryCommand::Walk as u8,
            param: 0.0,
        },
    )
    .await
    .unwrap();

    let got = tokio::time::timeout(
        Duration::from_secs(2),
        read_ipc_frame(&mut bbnav, IpcRole::VehicleClient),
    )
    .await
    .unwrap()
    .unwrap();
    let v_now = v_clock.now_us();
    match got {
        IpcFrame::SupervisoryCmd {
            sysid: 1,
            created_mono_us,
            deadline_mono_us,
            raw_cmd: 8,
            param,
        } => {
            assert_eq!(param, 0.0);
            assert!(deadline_mono_us > created_mono_us);
            // Must be strictly in vehicle monotonic clock domain (near 12 s, NOT ground 77 s!).
            assert!(deadline_mono_us < v_now + 1_000_000);
            assert!(deadline_mono_us > v_now);
        }
        other => panic!("unexpected frame at bbnav: {other:?}"),
    }

    // Return 0xB1 UxsTelemetry from bbnav -> vehicle -> RF -> ground -> bbops.
    let hb = make_mavlink_heartbeat(1);
    write_ipc_frame(
        &mut bbnav,
        &IpcFrame::UxsTelemetry {
            sysid: 1,
            mavlink_frame: hb.clone(),
        },
    )
    .await
    .unwrap();
    let telem_at_bbops = tokio::time::timeout(
        Duration::from_secs(2),
        read_ipc_frame(&mut bbops, IpcRole::GroundClient),
    )
    .await
    .unwrap()
    .unwrap();
    assert_eq!(
        telem_at_bbops,
        IpcFrame::UxsTelemetry {
            sysid: 1,
            mavlink_frame: hb,
        }
    );

    ground.stop().await;
    vehicle.stop().await;
    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn delayed_after_signing_velocity_and_arm_expire_on_first_delivery() {
    let dir = std::env::temp_dir().join(format!("bblink-delay-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let ground_sock = dir.join("ground.sock");
    let vehicle_sock = dir.join("vehicle.sock");

    let g_key = key_from_byte(0x52);
    let v_key = key_from_byte(0x62);
    let bbops_key = key_from_byte(0x72);
    let bbnav_key = key_from_byte(0x82);
    let g_hash = [0x12; 16];
    let v_hash = [0x22; 16];

    let g_clock = MonotonicClock::with_offset_us(90_000_000);
    let v_clock = MonotonicClock::with_offset_us(5_000_000);

    let route = VehicleRoute {
        sysid: 1,
        dest_hash: v_hash,
        domain: VehicleDomain::Rover,
    };

    // Inject 250 ms post-signing flight delay!
    let (ground, mut vehicle) = start_ground_and_vehicle_with_retry(
        |v_addr| {
            let mut init_tiers = HashMap::new();
            init_tiers.insert(1, IpcLinkTier::MeshHighRate);
            GroundDaemonConfig {
                local_dest_hash: g_hash,
                local_key: g_key.clone(),
                udp_bind: "127.0.0.1:0".parse().unwrap(),
                ground_ipc_path: Some(ground_sock.clone()),
                authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
                vehicles: vec![route],
                rf_peers: vec![RfPeerConfig {
                    dest_hash: v_hash,
                    pubkey: v_key.verifying_key_bytes(),
                    udp_addr: v_addr,
                }],
                initial_vehicle_tiers: init_tiers,
                clock: g_clock,
                test_tx_delay_ms: 250,
            }
        },
        |v_addr, g_addr| VehicleDaemonConfig {
            vehicle_route: route,
            local_key: v_key.clone(),
            udp_bind: v_addr,
            ground_peer: RfPeerConfig {
                dest_hash: g_hash,
                pubkey: g_key.verifying_key_bytes(),
                udp_addr: g_addr,
            },
            vehicle_ipc_path: Some(vehicle_sock.clone()),
            authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
            initial_link_tier: IpcLinkTier::MeshHighRate,
            clock: v_clock,
        },
    )
    .await;

    assert!(vehicle.wait_clock_locked(Duration::from_secs(2)).await);

    let mut bbops = connect_ipc_client(
        &ground_sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    let mut bbnav = connect_ipc_client(
        &vehicle_sock,
        IpcRole::VehicleClient,
        &bbnav_key,
        &v_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    let _ = read_ipc_frame(&mut bbops, IpcRole::GroundClient)
        .await
        .unwrap();
    let _ = read_ipc_frame(&mut bbnav, IpcRole::VehicleClient)
        .await
        .unwrap();

    // Send a 120 ms velocity and a 120 ms Arm; both suffer 250 ms post-signing delay -> MUST drop on first delivery!
    let g_now = g_clock.now_us();
    write_ipc_frame(
        &mut bbops,
        &IpcFrame::TeleopVelocity {
            sysid: 1,
            created_mono_us: g_now,
            deadline_mono_us: g_now + 120_000,
            frame: VEL_FRAME_LOCAL_NED,
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
    )
    .await
    .unwrap();
    write_ipc_frame(
        &mut bbops,
        &IpcFrame::SupervisoryCmd {
            sysid: 1,
            created_mono_us: g_now,
            deadline_mono_us: g_now + 120_000,
            raw_cmd: SupervisoryCommand::Arm as u8,
            param: 0.0,
        },
    )
    .await
    .unwrap();

    // Neither expired velocity nor expired Arm may reach bbnav!
    let res = tokio::time::timeout(
        Duration::from_millis(400),
        read_ipc_frame(&mut bbnav, IpcRole::VehicleClient),
    )
    .await;
    assert!(
        res.is_err(),
        "expired delayed velocity/Arm must be rejected on first delivery, got: {res:?}"
    );

    ground.stop().await;
    vehicle.stop().await;
    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Single-slot stop cancellation and observable CmdReject refusal
#[test]
fn rigid_stops_purge_and_fence_older_velocity_and_reject_pending_stop_velocity() {
    let rover = VehicleRoute {
        sysid: 1,
        dest_hash: [0x11; 16],
        domain: VehicleDomain::Rover,
    };
    let routes = RouteTable::new(&[rover]).unwrap();
    let mut tiers = HashMap::new();
    tiers.insert(1, IpcLinkTier::MeshHighRate);
    let mut sched = GroundScheduler::new(routes, &tiers, 1_000_000);

    // Queue Rover velocity, then Disarm before pumping: Disarm must purge the older velocity.
    sched
        .enqueue_velocity(
            1,
            1_010_000,
            1_210_000,
            VEL_FRAME_LOCAL_NED,
            1.5,
            0.0,
            0.0,
            0.0,
            1_010_000,
        )
        .unwrap();
    sched
        .enqueue_supervisory(
            1,
            1_020_000,
            2_020_000,
            SupervisoryCommand::Disarm as u8,
            0.0,
            1_020_000,
        )
        .unwrap();

    // Follow-on velocity while Disarm is still queued must be rejected with PendingStop.
    let err = sched
        .enqueue_velocity(
            1,
            1_025_000,
            1_225_000,
            VEL_FRAME_LOCAL_NED,
            1.2,
            0.0,
            0.0,
            0.0,
            1_025_000,
        )
        .unwrap_err();
    assert_eq!(
        *err,
        IpcFrame::CmdReject {
            sysid: 1,
            rejected_type: UXS_TELEOP_VELOCITY,
            rejected_cmd: 0x00,
            reason: CmdRejectReason::PendingStop,
        }
    );

    // Pump yields ONLY Disarm; older velocity was purged and never emitted after Disarm.
    assert!(matches!(
        sched.pop_next_tx(1_030_000),
        Some(ScheduledRfTx::UxsSupervisory { sysid: 1, payload, .. }) if payload[3] == SupervisoryCommand::Disarm as u8
    ));
    assert_eq!(sched.pop_next_tx(1_030_000), None);

    // Older velocity created before Disarm fence is rejected even after Disarm was pumped.
    let pre_fence = sched
        .enqueue_velocity(
            1,
            1_015_000,
            1_250_000,
            VEL_FRAME_LOCAL_NED,
            1.0,
            0.0,
            0.0,
            0.0,
            1_035_000,
        )
        .unwrap_err();
    assert_eq!(
        *pre_fence,
        IpcFrame::CmdReject {
            sysid: 1,
            rejected_type: UXS_TELEOP_VELOCITY,
            rejected_cmd: 0x00,
            reason: CmdRejectReason::ExpiredOrFuture,
        }
    );

    // Same purge + fence invariant for Hold on Rover.
    sched
        .enqueue_velocity(
            1,
            1_040_000,
            1_240_000,
            VEL_FRAME_LOCAL_NED,
            1.5,
            0.0,
            0.0,
            0.0,
            1_040_000,
        )
        .unwrap();
    sched
        .enqueue_supervisory(
            1,
            1_050_000,
            2_050_000,
            SupervisoryCommand::Hold as u8,
            0.0,
            1_050_000,
        )
        .unwrap();
    assert!(matches!(
        sched.pop_next_tx(1_055_000),
        Some(ScheduledRfTx::UxsSupervisory { sysid: 1, payload, .. }) if payload[3] == SupervisoryCommand::Hold as u8
    ));
    assert_eq!(sched.pop_next_tx(1_055_000), None);
}

// spec: bblink-ipc / Normative IPC wire table — UxsTelemetry and TeleopVelocity (ch=0x00)
#[test]
fn uxs_telemetry_validates_mavlink_v2_crc_0xb1_subset_and_heartbeat_custom_mode() {
    use bblink::ipc::validate_uxs_mavlink_v2;
    use bbnav::{
        MAV_CMD_NAV_LOITER_UNLIM, MAV_COMP_ID_AUTOPILOT1, MavlinkFrame, MavlinkMessage,
        decode_frame, encode_frame,
    };

    // Genuine 0xB1 HEARTBEAT passes both validate_uxs_mavlink_v2 and bbnav::decode_frame.
    let good_hb = make_mavlink_heartbeat(1);
    assert!(validate_uxs_mavlink_v2(&good_hb, 1));
    assert!(decode_frame(&good_hb).is_ok());

    // Zeroed-CRC heartbeat (previously accepted when only 0xFD/len/sysid were checked) MUST fail!
    let mut fake_crc = vec![0u8; 21];
    fake_crc[0] = 0xFD;
    fake_crc[1] = 9;
    fake_crc[4] = 1;
    fake_crc[5] = 1;
    fake_crc[6] = 1;
    assert!(!validate_uxs_mavlink_v2(&fake_crc, 1));

    // Single-bit CRC corruption fails.
    let mut bad_crc = good_hb.clone();
    *bad_crc.last_mut().unwrap() ^= 0x01;
    assert!(!validate_uxs_mavlink_v2(&bad_crc, 1));

    // Wrong sysid fails.
    assert!(!validate_uxs_mavlink_v2(&good_hb, 2));

    // Out-of-subset command message (#76 COMMAND_LONG) fails on telemetry ingress.
    let cmd_long = encode_frame(&MavlinkFrame {
        sequence: 2,
        system_id: 1,
        component_id: MAV_COMP_ID_AUTOPILOT1,
        message: MavlinkMessage::CommandLong(bbnav::mavlink::CommandLongMsg {
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: MAV_CMD_NAV_LOITER_UNLIM,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        }),
    })
    .unwrap();
    assert!(!validate_uxs_mavlink_v2(&cmd_long, 1));

    // Valid CRC heartbeat with non-0xB1 custom_mode magic fails.
    let bad_magic_hb = encode_frame(&MavlinkFrame {
        sequence: 3,
        system_id: 1,
        component_id: MAV_COMP_ID_AUTOPILOT1,
        message: MavlinkMessage::Heartbeat(bbnav::mavlink::HeartbeatMsg {
            custom_mode: 0xAA00_0000,
            mav_type: 0,
            autopilot: 0,
            base_mode: 0x01,
            system_status: 3,
            mavlink_version: 3,
        }),
    })
    .unwrap();
    assert!(!validate_uxs_mavlink_v2(&bad_magic_hb, 1));

    // Valid #1 SYS_STATUS inside the closed 0xB1 telemetry subset passes.
    let sys_status = encode_frame(&MavlinkFrame {
        sequence: 4,
        system_id: 1,
        component_id: MAV_COMP_ID_AUTOPILOT1,
        message: MavlinkMessage::SysStatus(bbnav::mavlink::SysStatusMsg {
            sensors_present: 0,
            sensors_enabled: 0,
            sensors_health: 0,
            load: 250,
            voltage_battery: 11_400,
            current_battery: -1,
            drop_rate_comm: 0,
            errors_comm: 0,
            errors_count1: 0,
            errors_count2: 0,
            errors_count3: 0,
            errors_count4: 0,
            battery_remaining: -1,
            sensors_present_extended: 0,
            sensors_enabled_extended: 0,
            sensors_health_extended: 0,
        }),
    })
    .unwrap();
    assert!(validate_uxs_mavlink_v2(&sys_status, 1));

    // Boundary valid & invalid 0xB1 HEARTBEAT custom_mode fields, domains, autopilot, base_mode, compid.
    let build_hb = |custom_mode: u32, mav_type: u8, autopilot: u8, base_mode: u8, compid: u8| {
        encode_frame(&MavlinkFrame {
            sequence: 5,
            system_id: 1,
            component_id: compid,
            message: MavlinkMessage::Heartbeat(bbnav::mavlink::HeartbeatMsg {
                custom_mode,
                mav_type,
                autopilot,
                base_mode,
                system_status: 3,
                mavlink_version: 3,
            }),
        })
        .unwrap()
    };
    let word = |tier: u8, domain: u8, mode: u8, auth: u8| -> u32 {
        u32::from_be_bytes([0xB1, tier << 4, (domain << 4) | mode, auth])
    };
    // All 5 valid domains + max valid nibbles (tier=3, mode=5, auth=3).
    for (dom, expected_mav_type) in [(0u8, 2u8), (1, 10), (2, 11), (3, 0), (4, 0)] {
        assert!(validate_uxs_mavlink_v2(
            &build_hb(word(3, dom, 5, 3), expected_mav_type, 0, 0x01, 1),
            1
        ));
        // Wrong mav_type rejected.
        assert!(!validate_uxs_mavlink_v2(
            &build_hb(
                word(3, dom, 5, 3),
                expected_mav_type.wrapping_add(1),
                0,
                0x01,
                1
            ),
            1
        ));
    }
    // Out-of-range tier (4, 5), domain (5, 6), mode (6, 7), auth (4, 5), autopilot (1), base_mode (0), compid (0).
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(4, 0, 0, 0), 2, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(5, 0, 0, 0), 2, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 5, 0, 0), 0, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 6, 0, 0), 0, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 0, 6, 0), 2, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 0, 7, 0), 2, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 0, 0, 4), 2, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 0, 0, 5), 2, 0, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 0, 0, 0), 2, 1, 0x01, 1),
        1
    ));
    assert!(!validate_uxs_mavlink_v2(
        &build_hb(word(0, 0, 0, 0), 2, 0, 0x00, 1),
        1
    ));
    // Zero compid rejected (patch frame[6]=0 + recompute CRC).
    let mut comp0 = build_hb(word(0, 0, 0, 0), 2, 0, 0x01, 1);
    comp0[6] = 0;
    let c0_end = comp0.len() - 2;
    let c0 = bbnav::mavlink::crc16_mcrf4xx(&comp0[1..c0_end], 50);
    comp0[c0_end..].copy_from_slice(&c0.to_le_bytes());
    assert!(!validate_uxs_mavlink_v2(&comp0, 1));

    // Nonzero high message-ID bytes (frame[8]=1 -> msg_id 256, frame[9]=1 -> msg_id 65536) rejected.
    for idx in [8usize, 9usize] {
        let mut hi_id = build_hb(word(0, 0, 0, 0), 2, 0, 0x01, 1);
        hi_id[idx] = 1;
        let end = hi_id.len() - 2;
        let crc = bbnav::mavlink::crc16_mcrf4xx(&hi_id[1..end], 50);
        hi_id[end..].copy_from_slice(&crc.to_le_bytes());
        assert!(!validate_uxs_mavlink_v2(&hi_id, 1));
    }

    // Differential validation against bbnav::mavlink::decode_received across all 7 allowed
    // messages: empty (0-byte) payloads must be rejected by BOTH; #1 SYS_STATUS load boundary
    // 1000 vs 1001 and zero-extended truncated payloads must agree; #253 STATUSTEXT UTF-8 must agree.
    let build_raw_v2 = |msg_id: u8, crc_extra: u8, payload: &[u8]| -> Vec<u8> {
        let mut frame = Vec::with_capacity(12 + payload.len());
        frame.extend_from_slice(&[0xFD, payload.len() as u8, 0x00, 0x00, 7, 1, 1, msg_id, 0, 0]);
        frame.extend_from_slice(payload);
        let crc = bbnav::mavlink::crc16_mcrf4xx(&frame[1..], crc_extra);
        frame.extend_from_slice(&crc.to_le_bytes());
        frame
    };
    for (msg_id, crc_extra) in [
        (0u8, 50u8),
        (1, 124),
        (31, 246),
        (32, 185),
        (33, 104),
        (77, 143),
        (253, 83),
    ] {
        let empty = build_raw_v2(msg_id, crc_extra, &[]);
        assert!(
            !validate_uxs_mavlink_v2(&empty, 1),
            "empty 0-byte payload for msg_id={msg_id} must be rejected"
        );
        assert!(
            bbnav::mavlink::decode_received(&empty).is_err(),
            "bbnav decoder must also reject empty 0-byte payload for msg_id={msg_id}"
        );
    }

    // #1 SYS_STATUS load boundary: 1000 accepted by both, 1001 rejected by both (truncated 14 B & full 43 B).
    let mut sys_1000 = [0u8; 14];
    sys_1000[12..14].copy_from_slice(&1000u16.to_le_bytes());
    let f_sys_1000 = build_raw_v2(1, 124, &sys_1000);
    assert!(validate_uxs_mavlink_v2(&f_sys_1000, 1));
    assert!(bbnav::mavlink::decode_received(&f_sys_1000).is_ok());

    let mut sys_1001 = [0u8; 14];
    sys_1001[12..14].copy_from_slice(&1001u16.to_le_bytes());
    let f_sys_1001 = build_raw_v2(1, 124, &sys_1001);
    assert!(!validate_uxs_mavlink_v2(&f_sys_1001, 1));
    assert!(bbnav::mavlink::decode_received(&f_sys_1001).is_err());

    // Truncated 13-byte #1 SYS_STATUS: high byte of load zero-extends to 0 -> load <= 255 -> both accept.
    let mut sys_13 = [0u8; 13];
    sys_13[12] = 0xE8; // 232 <= 1000 when zero-extended
    let f_sys_13 = build_raw_v2(1, 124, &sys_13);
    assert!(validate_uxs_mavlink_v2(&f_sys_13, 1));
    assert!(bbnav::mavlink::decode_received(&f_sys_13).is_ok());

    // #253 STATUSTEXT valid UTF-8 vs invalid UTF-8 (0xFF before NUL) must agree with bbnav decoder.
    let st_ok = build_raw_v2(253, 83, &[6, b'O', b'K', 0]);
    assert!(validate_uxs_mavlink_v2(&st_ok, 1));
    assert!(bbnav::mavlink::decode_received(&st_ok).is_ok());
    let st_bad_utf8 = build_raw_v2(253, 83, &[6, 0xFF, b'x', 0]);
    assert!(!validate_uxs_mavlink_v2(&st_bad_utf8, 1));
    assert!(bbnav::mavlink::decode_received(&st_bad_utf8).is_err());

    // Handshake retry pacing exact boundary on RfPeerSession::maybe_start_handshake.
    let mut retry_sess = RfPeerSession::new([0x31; 16], [0x32; 16]);
    assert!(
        retry_sess
            .maybe_start_handshake(1_000_000, 500_000)
            .unwrap()
            .is_some()
    );
    assert!(
        retry_sess
            .maybe_start_handshake(1_499_999, 500_000)
            .unwrap()
            .is_none()
    );
    assert!(
        retry_sess
            .maybe_start_handshake(1_500_000, 500_000)
            .unwrap()
            .is_some()
    );
}

// spec: bblink-ipc / Optional 0600 Unix stream socket and 6-byte LE header
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn owned_uds_socket_fails_closed_on_occupied_paths_and_preserves_replaced_files() {
    let dir = std::env::temp_dir().join(format!("bblink-owned-sock-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    // 1. Pre-existing regular sentinel file must NEVER be unlinked or overwritten.
    let sentinel = dir.join("sentinel.sock");
    std::fs::write(&sentinel, b"do-not-delete").unwrap();
    let err = bind_unix_0600(&sentinel).unwrap_err();
    assert_eq!(err.kind(), std::io::ErrorKind::AlreadyExists);
    assert_eq!(std::fs::read(&sentinel).unwrap(), b"do-not-delete");

    // 2. Live listener cannot be removed or stolen by a second bind.
    let live_sock = dir.join("live.sock");
    let (_listener1, mut owned1) = bind_unix_0600(&live_sock).unwrap();
    let err2 = bind_unix_0600(&live_sock).unwrap_err();
    assert_eq!(err2.kind(), std::io::ErrorKind::AlreadyExists);
    assert!(live_sock.exists());
    owned1.cleanup();
    assert!(!live_sock.exists());

    // 3. Path replacement while daemon runs: daemon shutdown MUST NOT unlink the new file!
    let repl_sock = dir.join("replaced.sock");
    let g_key = key_from_byte(0x55);
    let v_key = key_from_byte(0x65);
    let bbops_key = key_from_byte(0x75);
    let route = VehicleRoute {
        sysid: 1,
        dest_hash: [0x25; 16],
        domain: VehicleDomain::Rover,
    };
    let ground = start_ground_daemon(GroundDaemonConfig {
        local_dest_hash: [0x15; 16],
        local_key: g_key,
        udp_bind: "127.0.0.1:0".parse().unwrap(),
        ground_ipc_path: Some(repl_sock.clone()),
        authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
        vehicles: vec![route],
        rf_peers: vec![RfPeerConfig {
            dest_hash: [0x25; 16],
            pubkey: v_key.verifying_key_bytes(),
            udp_addr: "127.0.0.1:19999".parse().unwrap(),
        }],
        initial_vehicle_tiers: HashMap::new(),
        clock: MonotonicClock::host_monotonic(),
        test_tx_delay_ms: 0,
    })
    .await
    .unwrap();
    std::fs::remove_file(&repl_sock).unwrap();
    std::fs::write(&repl_sock, b"replacement-file").unwrap();
    ground.stop().await;
    assert_eq!(
        std::fs::read(&repl_sock).unwrap(),
        b"replacement-file",
        "shutdown must only unlink its own socket inode"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Individually unique static vehicle routes
// spec: bblink-ipc / Full per-vehicle initial LinkState snapshot
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn daemon_rejects_duplicate_missing_or_unmapped_rf_peers_before_binding_sockets() {
    let dir = std::env::temp_dir().join(format!("bblink-bad-peers-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    let g_key = key_from_byte(0x56);
    let v1_key = key_from_byte(0x66);
    let v2_key = key_from_byte(0x67);
    let bbops_key = key_from_byte(0x76);
    let r1 = VehicleRoute {
        sysid: 1,
        dest_hash: [0x31; 16],
        domain: VehicleDomain::Rover,
    };
    let r2 = VehicleRoute {
        sysid: 2,
        dest_hash: [0x32; 16],
        domain: VehicleDomain::Biped,
    };

    // Duplicate RF peer dest_hash fails before binding UDS socket.
    let sock_dup = dir.join("dup.sock");
    assert!(
        start_ground_daemon(GroundDaemonConfig {
            local_dest_hash: [0x16; 16],
            local_key: g_key.clone(),
            udp_bind: "127.0.0.1:0".parse().unwrap(),
            ground_ipc_path: Some(sock_dup.clone()),
            authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
            vehicles: vec![r1],
            rf_peers: vec![
                RfPeerConfig {
                    dest_hash: r1.dest_hash,
                    pubkey: v1_key.verifying_key_bytes(),
                    udp_addr: "127.0.0.1:19991".parse().unwrap(),
                },
                RfPeerConfig {
                    dest_hash: r1.dest_hash,
                    pubkey: v2_key.verifying_key_bytes(),
                    udp_addr: "127.0.0.1:19992".parse().unwrap(),
                },
            ],
            initial_vehicle_tiers: HashMap::new(),
            clock: MonotonicClock::host_monotonic(),
            test_tx_delay_ms: 0,
        })
        .await
        .is_err()
    );
    assert!(!sock_dup.exists());

    // Mapped vehicle missing RF peer fails before binding UDS socket.
    let sock_miss = dir.join("miss.sock");
    assert!(
        start_ground_daemon(GroundDaemonConfig {
            local_dest_hash: [0x16; 16],
            local_key: g_key.clone(),
            udp_bind: "127.0.0.1:0".parse().unwrap(),
            ground_ipc_path: Some(sock_miss.clone()),
            authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
            vehicles: vec![r1, r2],
            rf_peers: vec![RfPeerConfig {
                dest_hash: r1.dest_hash,
                pubkey: v1_key.verifying_key_bytes(),
                udp_addr: "127.0.0.1:19991".parse().unwrap(),
            }],
            initial_vehicle_tiers: HashMap::new(),
            clock: MonotonicClock::host_monotonic(),
            test_tx_delay_ms: 0,
        })
        .await
        .is_err()
    );
    assert!(!sock_miss.exists());

    // Unmapped RF peer fails before binding UDS socket.
    let sock_extra = dir.join("extra.sock");
    assert!(
        start_ground_daemon(GroundDaemonConfig {
            local_dest_hash: [0x16; 16],
            local_key: g_key,
            udp_bind: "127.0.0.1:0".parse().unwrap(),
            ground_ipc_path: Some(sock_extra.clone()),
            authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
            vehicles: vec![r1],
            rf_peers: vec![
                RfPeerConfig {
                    dest_hash: r1.dest_hash,
                    pubkey: v1_key.verifying_key_bytes(),
                    udp_addr: "127.0.0.1:19991".parse().unwrap(),
                },
                RfPeerConfig {
                    dest_hash: r2.dest_hash,
                    pubkey: v2_key.verifying_key_bytes(),
                    udp_addr: "127.0.0.1:19992".parse().unwrap(),
                },
            ],
            initial_vehicle_tiers: HashMap::new(),
            clock: MonotonicClock::host_monotonic(),
            test_tx_delay_ms: 0,
        })
        .await
        .is_err()
    );
    assert!(!sock_extra.exists());

    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Optional 0600 Unix stream socket and 6-byte LE header
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn malformed_header_only_closes_connection_immediately_before_body_and_allows_reconnect() {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    let dir = std::env::temp_dir().join(format!("bblink-bad-hdr-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let sock = dir.join("ground.sock");

    let g_key = key_from_byte(0x57);
    let v_key = key_from_byte(0x68);
    let bbops_key = key_from_byte(0x77);
    let route = VehicleRoute {
        sysid: 1,
        dest_hash: [0x37; 16],
        domain: VehicleDomain::Rover,
    };
    let ground = start_ground_daemon(GroundDaemonConfig {
        local_dest_hash: [0x17; 16],
        local_key: g_key.clone(),
        udp_bind: "127.0.0.1:0".parse().unwrap(),
        ground_ipc_path: Some(sock.clone()),
        authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
        vehicles: vec![route],
        rf_peers: vec![RfPeerConfig {
            dest_hash: route.dest_hash,
            pubkey: v_key.verifying_key_bytes(),
            udp_addr: "127.0.0.1:19993".parse().unwrap(),
        }],
        initial_vehicle_tiers: HashMap::new(),
        clock: MonotonicClock::host_monotonic(),
        test_tx_delay_ms: 0,
    })
    .await
    .unwrap();

    // 1. Complete handshake + drain initial LinkState, then send ONLY a 6-byte header claiming
    //    TeleopVelocity (0x02) with payload_len=33 (contradicting fixed 34 B) and NO body bytes.
    let mut bad_cli = connect_ipc_client(
        &sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    let _ = read_ipc_frame(&mut bad_cli, IpcRole::GroundClient)
        .await
        .unwrap();
    bad_cli
        .write_all(&[IPC_VERSION, CH_UXS, UXS_TELEOP_VELOCITY, FLAG_NONE, 33, 0])
        .await
        .unwrap();
    bad_cli.flush().await.unwrap();

    // Server must close IMMEDIATELY (<< 2 s handshake timeout) without waiting for 33 body bytes!
    let mut byte = [0u8; 1];
    let eof = tokio::time::timeout(Duration::from_millis(300), bad_cli.read(&mut byte))
        .await
        .expect("server must close malformed header immediately without waiting for body")
        .unwrap();
    assert_eq!(eof, 0, "expected immediate EOF after bad header");
    drop(bad_cli);

    // 2. Fresh client reconnects cleanly and receives the initial LinkState snapshot.
    let mut good_cli = connect_ipc_client(
        &sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    assert!(matches!(
        read_ipc_frame(&mut good_cli, IpcRole::GroundClient)
            .await
            .unwrap(),
        IpcFrame::LinkState {
            dest_hash,
            link_tier: IpcLinkTier::Unavailable,
        } if dest_hash == route.dest_hash
    ));

    ground.stop().await;
    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
// spec: bblink-ipc / Individually unique static vehicle routes
// spec: bblink-ipc / Full per-vehicle initial LinkState snapshot
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn rf_session_recovers_across_60ms_rtt_lost_confirm_and_ground_vehicle_restarts_with_tier_deltas()
 {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    use tokio::net::UdpSocket;

    let dir = std::env::temp_dir().join(format!("bblink-rf-recov-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let ground_sock = dir.join("ground.sock");
    let vehicle_sock = dir.join("vehicle.sock");

    let g_key = key_from_byte(0x58);
    let v_key = key_from_byte(0x69);
    let bbops_key = key_from_byte(0x78);
    let bbnav_key = key_from_byte(0x88);
    let g_hash = [0x18; 16];
    let v_hash = [0x28; 16];
    let route = VehicleRoute {
        sysid: 1,
        dest_hash: v_hash,
        domain: VehicleDomain::Rover,
    };

    // Reserve ports: vehicle <-> proxy_v / proxy_g <-> ground so we can inject 60 ms RTT + drop first Confirm!
    // Bind ground1 and vehicle directly on 127.0.0.1:0 (zero drop-then-rebind race!).
    let proxy_v = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
    let proxy_g = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
    let proxy_v_addr = proxy_v.local_addr().unwrap();
    let proxy_g_addr = proxy_g.local_addr().unwrap();

    // Ground starts with vehicle Unavailable; liveness from successful handshake must promote to MeshHighRate.
    let ground1 = start_ground_daemon(GroundDaemonConfig {
        local_dest_hash: g_hash,
        local_key: g_key.clone(),
        udp_bind: "127.0.0.1:0".parse().unwrap(),
        ground_ipc_path: Some(ground_sock.clone()),
        authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
        vehicles: vec![route],
        rf_peers: vec![RfPeerConfig {
            dest_hash: v_hash,
            pubkey: v_key.verifying_key_bytes(),
            udp_addr: proxy_g_addr,
        }],
        initial_vehicle_tiers: HashMap::new(),
        clock: MonotonicClock::host_monotonic(),
        test_tx_delay_ms: 0,
    })
    .await
    .unwrap();
    let g_addr = ground1.udp_addr();

    let mut bbops1 = connect_ipc_client(
        &ground_sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    assert_eq!(
        read_ipc_frame(&mut bbops1, IpcRole::GroundClient)
            .await
            .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::Unavailable,
        }
    );

    let mut vehicle = start_vehicle_daemon(VehicleDaemonConfig {
        vehicle_route: route,
        local_key: v_key.clone(),
        udp_bind: "127.0.0.1:0".parse().unwrap(),
        ground_peer: RfPeerConfig {
            dest_hash: g_hash,
            pubkey: g_key.verifying_key_bytes(),
            udp_addr: proxy_v_addr,
        },
        vehicle_ipc_path: Some(vehicle_sock.clone()),
        authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
        initial_link_tier: IpcLinkTier::Unavailable,
        clock: MonotonicClock::host_monotonic(),
    })
    .await
    .unwrap();
    let v_addr = vehicle.udp_addr();

    let drop_next_confirm = Arc::new(AtomicBool::new(true));
    let drop_flag = Arc::clone(&drop_next_confirm);
    let pv1 = Arc::clone(&proxy_v);
    let pg1 = Arc::clone(&proxy_g);
    let fwd_v_to_g = tokio::spawn(async move {
        let mut buf = [0u8; 2048];
        while let Ok((n, _)) = pv1.recv_from(&mut buf).await {
            let pkt = buf[..n].to_vec();
            // Inner LinkCtrl op byte sits at offset 60; 0x05 = SessionConfirm.
            if pkt.len() > 60
                && pkt[1] == 0xFF
                && pkt[60] == 0x05
                && drop_flag.swap(false, Ordering::SeqCst)
            {
                continue;
            }
            let pg_c = Arc::clone(&pg1);
            tokio::spawn(async move {
                tokio::time::sleep(Duration::from_millis(30)).await;
                let _ = pg_c.send_to(&pkt, g_addr).await;
            });
        }
    });
    let pv2 = Arc::clone(&proxy_v);
    let pg2 = Arc::clone(&proxy_g);
    let fwd_g_to_v = tokio::spawn(async move {
        let mut buf = [0u8; 2048];
        while let Ok((n, _)) = pg2.recv_from(&mut buf).await {
            let pkt = buf[..n].to_vec();
            let pv_c = Arc::clone(&pv2);
            tokio::spawn(async move {
                tokio::time::sleep(Duration::from_millis(30)).await;
                let _ = pv_c.send_to(&pkt, v_addr).await;
            });
        }
    });

    // Even with 60 ms RTT AND the first SessionConfirm dropped, vehicle must retry and lock!
    assert!(
        vehicle.wait_clock_locked(Duration::from_secs(3)).await,
        "vehicle must recover across 60 ms RTT and dropped first SessionConfirm"
    );
    assert!(!drop_next_confirm.load(Ordering::SeqCst));

    // Ground must emit the LinkState delta Unavailable -> MeshHighRate upon liveness.
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbops1, IpcRole::GroundClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        }
    );

    // Wait for vehicle LinkPong to complete the 60 ms RTT and lock clock/tier before connecting bbnav.
    assert!(vehicle.wait_clock_locked(Duration::from_secs(2)).await);

    // Relay vehicle CmdReject -> ground -> bbops over the recovered session.
    let mut bbnav = connect_ipc_client(
        &vehicle_sock,
        IpcRole::VehicleClient,
        &bbnav_key,
        &v_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    assert_eq!(
        read_ipc_frame(&mut bbnav, IpcRole::VehicleClient)
            .await
            .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        }
    );
    write_ipc_frame(
        &mut bbnav,
        &IpcFrame::CmdReject {
            sysid: 1,
            rejected_type: UXS_SUPERVISORY_CMD,
            rejected_cmd: SupervisoryCommand::Rtl as u8,
            reason: CmdRejectReason::InvalidFields,
        },
    )
    .await
    .unwrap();
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbops1, IpcRole::GroundClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::CmdReject {
            sysid: 1,
            rejected_type: UXS_SUPERVISORY_CMD,
            rejected_cmd: SupervisoryCommand::Rtl as u8,
            reason: CmdRejectReason::InvalidFields,
        }
    );

    // Stop ground for 1.3 s (tripping vehicle liveness -> Unavailable), then restart on SAME UDP addr!
    drop(bbops1);
    ground1.stop().await;
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbnav, IpcRole::VehicleClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::Unavailable,
        }
    );

    let ground2 = start_ground_daemon(GroundDaemonConfig {
        local_dest_hash: g_hash,
        local_key: g_key.clone(),
        udp_bind: g_addr,
        ground_ipc_path: Some(ground_sock.clone()),
        authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
        vehicles: vec![route],
        rf_peers: vec![RfPeerConfig {
            dest_hash: v_hash,
            pubkey: v_key.verifying_key_bytes(),
            udp_addr: proxy_g_addr,
        }],
        initial_vehicle_tiers: HashMap::new(),
        clock: MonotonicClock::host_monotonic(),
        test_tx_delay_ms: 0,
    })
    .await
    .unwrap();

    // Vehicle must relock within 3 s and emit MeshHighRate back to bbnav!
    assert!(
        vehicle.wait_clock_locked(Duration::from_secs(3)).await,
        "vehicle must relock after ground restart on same UDP address"
    );
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbnav, IpcRole::VehicleClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        }
    );

    // Reconnecting bbops sees the live MeshHighRate snapshot unchanged.
    let mut bbops2 = connect_ipc_client(
        &ground_sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    assert_eq!(
        read_ipc_frame(&mut bbops2, IpcRole::GroundClient)
            .await
            .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        }
    );

    // Stopping vehicle causes ground2 liveness timeout -> Unavailable delta + velocity refusal (reason=5).
    drop(bbnav);
    vehicle.stop().await;
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbops2, IpcRole::GroundClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::Unavailable,
        }
    );
    let t_before_recovery = MonotonicClock::host_monotonic().now_us();
    write_ipc_frame(
        &mut bbops2,
        &IpcFrame::TeleopVelocity {
            sysid: 1,
            created_mono_us: t_before_recovery,
            deadline_mono_us: t_before_recovery + 250_000,
            frame: VEL_FRAME_LOCAL_NED,
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
    )
    .await
    .unwrap();
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbops2, IpcRole::GroundClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::CmdReject {
            sysid: 1,
            rejected_type: UXS_TELEOP_VELOCITY,
            rejected_cmd: 0x00,
            reason: CmdRejectReason::VelocityUnavailableTier,
        }
    );

    // Restarting vehicle restores MeshHighRate with a recovery fence rejecting pre-recovery velocity.
    let mut vehicle2 = start_vehicle_daemon(VehicleDaemonConfig {
        vehicle_route: route,
        local_key: v_key,
        udp_bind: v_addr,
        ground_peer: RfPeerConfig {
            dest_hash: g_hash,
            pubkey: g_key.verifying_key_bytes(),
            udp_addr: proxy_v_addr,
        },
        vehicle_ipc_path: Some(vehicle_sock),
        authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
        initial_link_tier: IpcLinkTier::Unavailable,
        clock: MonotonicClock::host_monotonic(),
    })
    .await
    .unwrap();
    assert!(vehicle2.wait_clock_locked(Duration::from_secs(3)).await);
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbops2, IpcRole::GroundClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::LinkState {
            dest_hash: v_hash,
            link_tier: IpcLinkTier::MeshHighRate,
        }
    );
    write_ipc_frame(
        &mut bbops2,
        &IpcFrame::TeleopVelocity {
            sysid: 1,
            created_mono_us: t_before_recovery,
            deadline_mono_us: t_before_recovery + 290_000,
            frame: VEL_FRAME_LOCAL_NED,
            vx_m_s: 1.0,
            vy_m_s: 0.0,
            vz_m_s: 0.0,
            yaw_rate_rad_s: 0.0,
        },
    )
    .await
    .unwrap();
    assert_eq!(
        tokio::time::timeout(
            Duration::from_secs(2),
            read_ipc_frame(&mut bbops2, IpcRole::GroundClient),
        )
        .await
        .unwrap()
        .unwrap(),
        IpcFrame::CmdReject {
            sysid: 1,
            rejected_type: UXS_TELEOP_VELOCITY,
            rejected_cmd: 0x00,
            reason: CmdRejectReason::ExpiredOrFuture,
        }
    );

    fwd_v_to_g.abort();
    fwd_g_to_v.abort();
    ground2.stop().await;
    vehicle2.stop().await;
    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Optional 0600 Unix stream socket and 6-byte LE header
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn bblink_cli_binary_smoke_tests_passive_ground_ipc_and_vehicle_ipc() {
    use std::process::Stdio;

    fn hex_encode(bytes: &[u8]) -> String {
        let mut s = String::with_capacity(bytes.len() * 2);
        for b in bytes {
            use std::fmt::Write as _;
            let _ = write!(&mut s, "{b:02x}");
        }
        s
    }

    fn write_0600_seed(path: &std::path::Path, seed: &[u8; 32]) {
        std::fs::write(path, seed).unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600)).unwrap();
        }
    }

    let bin = env!("CARGO_BIN_EXE_bblink");
    let dir = std::env::temp_dir().join(format!("bblink-cli-smoke-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();

    // 1. Empty invocation stays passive (exits 0, opens zero sockets).
    let passive = std::process::Command::new(bin).output().unwrap();
    assert!(passive.status.success());
    let stdout = String::from_utf8_lossy(&passive.stdout);
    assert!(stdout.contains("zero sockets opened"), "stdout={stdout}");

    // 2. Bad CLI args exit 2.
    let bad = std::process::Command::new(bin)
        .arg("--unknown-flag")
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));

    // 3. Built binary --ground-ipc and --vehicle-ipc modes handshake to Ready + 17 B LinkState.
    let g_seed = [0x91u8; 32];
    let v_seed = [0x92u8; 32];
    let bbops_key = key_from_byte(0x93);
    let bbnav_key = key_from_byte(0x94);
    let g_key = RedactedSigningKey::from_bytes(&g_seed);
    let v_key = RedactedSigningKey::from_bytes(&v_seed);
    let g_key_path = dir.join("g.key");
    let v_key_path = dir.join("v.key");
    write_0600_seed(&g_key_path, &g_seed);
    write_0600_seed(&v_key_path, &v_seed);

    let g_sock = dir.join("ground.sock");
    let v_sock = dir.join("vehicle.sock");
    let g_hash = [0x41u8; 16];
    let v_hash = [0x42u8; 16];

    let (mut g_child, mut v_child) = {
        let mut spawned = None;
        for attempt in 0..8 {
            let _udp_bind_guard = UDP_BIND_LOCK.lock().await;
            let _ = std::fs::remove_file(&g_sock);
            let _ = std::fs::remove_file(&v_sock);
            let g_probe = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            let v_probe = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
            let g_addr = g_probe.local_addr().unwrap();
            let v_addr = v_probe.local_addr().unwrap();
            drop(g_probe);
            drop(v_probe);

            let vehicle_spec = format!(
                "1:{}:biped:{}:{v_addr}",
                hex_encode(&v_hash),
                hex_encode(&v_key.verifying_key_bytes())
            );
            let mut g_child = std::process::Command::new(bin)
                .args([
                    "--ground-ipc",
                    g_sock.to_str().unwrap(),
                    "--local-dest-hash",
                    &hex_encode(&g_hash),
                    "--local-key",
                    g_key_path.to_str().unwrap(),
                    "--udp-bind",
                    &g_addr.to_string(),
                    "--authorized-client-pubkey",
                    &hex_encode(&bbops_key.verifying_key_bytes()),
                    "--vehicle",
                    &vehicle_spec,
                ])
                .stdout(Stdio::null())
                .stderr(Stdio::piped())
                .spawn()
                .unwrap();

            let mut v_child = std::process::Command::new(bin)
                .args([
                    "--vehicle-ipc",
                    v_sock.to_str().unwrap(),
                    "--sysid",
                    "1",
                    "--domain",
                    "biped",
                    "--local-dest-hash",
                    &hex_encode(&v_hash),
                    "--local-key",
                    v_key_path.to_str().unwrap(),
                    "--udp-bind",
                    &v_addr.to_string(),
                    "--authorized-client-pubkey",
                    &hex_encode(&bbnav_key.verifying_key_bytes()),
                    "--ground-dest-hash",
                    &hex_encode(&g_hash),
                    "--ground-pubkey",
                    &hex_encode(&g_key.verifying_key_bytes()),
                    "--ground-udp",
                    &g_addr.to_string(),
                ])
                .stdout(Stdio::null())
                .stderr(Stdio::piped())
                .spawn()
                .unwrap();

            let deadline = std::time::Instant::now() + Duration::from_secs(3);
            let mut failed_addr = false;
            while (!g_sock.exists() || !v_sock.exists()) && std::time::Instant::now() < deadline {
                if g_child.try_wait().unwrap().is_some() || v_child.try_wait().unwrap().is_some() {
                    failed_addr = true;
                    break;
                }
                tokio::time::sleep(Duration::from_millis(20)).await;
            }
            if !failed_addr && g_sock.exists() && v_sock.exists() {
                spawned = Some((g_child, v_child));
                break;
            }
            let _ = g_child.kill();
            let _ = v_child.kill();
            let _ = g_child.wait();
            let _ = v_child.wait();
            assert!(
                attempt < 7,
                "ground/vehicle CLI binaries failed to bind sockets after retries"
            );
        }
        spawned.unwrap()
    };

    let mut bbops = connect_ipc_client(
        &g_sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    let mut bbnav = connect_ipc_client(
        &v_sock,
        IpcRole::VehicleClient,
        &bbnav_key,
        &v_key.verifying_key_bytes(),
    )
    .await
    .unwrap();

    let ls_g = tokio::time::timeout(
        Duration::from_secs(2),
        read_ipc_frame(&mut bbops, IpcRole::GroundClient),
    )
    .await
    .unwrap()
    .unwrap();
    assert!(matches!(ls_g, IpcFrame::LinkState { dest_hash, .. } if dest_hash == v_hash));
    let ls_v = tokio::time::timeout(
        Duration::from_secs(2),
        read_ipc_frame(&mut bbnav, IpcRole::VehicleClient),
    )
    .await
    .unwrap()
    .unwrap();
    assert!(matches!(ls_v, IpcFrame::LinkState { dest_hash, .. } if dest_hash == v_hash));

    drop(bbops);
    drop(bbnav);

    // Send real SIGTERM (graceful shutdown) and verify clean exit 0 + owned socket removal
    // BEFORE deleting the test directory!
    #[cfg(unix)]
    {
        for child in [&mut g_child, &mut v_child] {
            let pid = child.id().to_string();
            let sig_status = std::process::Command::new("/bin/kill")
                .args(["-TERM", &pid])
                .status()
                .unwrap();
            assert!(sig_status.success(), "SIGTERM failed for pid {pid}");
        }
        let g_exit = g_child.wait().unwrap();
        let v_exit = v_child.wait().unwrap();
        assert!(
            g_exit.success(),
            "ground bblink must exit 0 on SIGTERM (got {g_exit:?})"
        );
        assert!(
            v_exit.success(),
            "vehicle bblink must exit 0 on SIGTERM (got {v_exit:?})"
        );
        assert!(
            !g_sock.exists(),
            "ground bblink must unlink its owned UDS socket on graceful SIGTERM shutdown"
        );
        assert!(
            !v_sock.exists(),
            "vehicle bblink must unlink its owned UDS socket on graceful SIGTERM shutdown"
        );
    }
    #[cfg(not(unix))]
    {
        let _ = g_child.kill();
        let _ = v_child.kill();
        let _ = g_child.wait();
        let _ = v_child.wait();
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// spec: bblink-ipc / Full per-vehicle initial LinkState snapshot
// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn link_state_watch_delivers_both_initial_records_and_coalesced_updates_across_traffic() {
    use tokio::time::Duration;

    let dir = std::env::temp_dir().join(format!("bblink-ls-watch-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let g_sock = dir.join("ground.sock");
    let v_sock = dir.join("vehicle.sock");

    let g_key = key_from_byte(0xA1);
    let v1_key = key_from_byte(0xA2);
    let v2_key = key_from_byte(0xA3);
    let bbops_key = key_from_byte(0xA4);
    let bbnav_key = key_from_byte(0xA5);

    let g_hash = [0x60u8; 16];
    let v1_hash = [0x61u8; 16];
    let v2_hash = [0x62u8; 16];

    let r1 = VehicleRoute {
        sysid: 1,
        dest_hash: v1_hash,
        domain: VehicleDomain::Rover,
    };
    let r2 = VehicleRoute {
        sysid: 2,
        dest_hash: v2_hash,
        domain: VehicleDomain::Biped,
    };

    let ground = start_ground_daemon(GroundDaemonConfig {
        local_dest_hash: g_hash,
        local_key: g_key.clone(),
        udp_bind: "127.0.0.1:0".parse().unwrap(),
        ground_ipc_path: Some(g_sock.clone()),
        authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
        vehicles: vec![r1, r2],
        rf_peers: vec![
            RfPeerConfig {
                dest_hash: v1_hash,
                pubkey: v1_key.verifying_key_bytes(),
                udp_addr: "127.0.0.1:9".parse().unwrap(),
            },
            RfPeerConfig {
                dest_hash: v2_hash,
                pubkey: v2_key.verifying_key_bytes(),
                udp_addr: "127.0.0.1:9".parse().unwrap(),
            },
        ],
        initial_vehicle_tiers: HashMap::new(),
        clock: MonotonicClock::host_monotonic(),
        test_tx_delay_ms: 0,
    })
    .await
    .unwrap();

    // 1. Ground: connect bbops, do NOT read snapshot yet, immediately mutate vehicle 1 tier
    //    while snapshot writes are in flight -> BOTH vehicles' initial records and latest v1 tier
    //    MUST arrive regardless of whether the v1 update won the race before snapshot capture!
    let mut bbops = connect_ipc_client(
        &g_sock,
        IpcRole::GroundClient,
        &bbops_key,
        &g_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    assert!(ground.set_vehicle_tier(1, IpcLinkTier::MeshHighRate).await);

    let mut observed_v1 = None;
    let mut observed_v2 = None;
    let mut seen_v1 = false;
    let mut seen_v2 = false;
    let mut frame_count = 0usize;
    let deadline = std::time::Instant::now() + Duration::from_secs(2);
    while std::time::Instant::now() < deadline
        && !(seen_v1
            && seen_v2
            && observed_v1 == Some(IpcLinkTier::MeshHighRate)
            && observed_v2 == Some(IpcLinkTier::Unavailable))
    {
        if let Ok(Ok(IpcFrame::LinkState {
            dest_hash,
            link_tier,
        })) = tokio::time::timeout(
            Duration::from_millis(200),
            read_ipc_frame(&mut bbops, IpcRole::GroundClient),
        )
        .await
        {
            frame_count += 1;
            if dest_hash == v1_hash {
                seen_v1 = true;
                observed_v1 = Some(link_tier);
            } else if dest_hash == v2_hash {
                seen_v2 = true;
                observed_v2 = Some(link_tier);
            }
        }
    }
    assert!(
        seen_v1 && seen_v2 && frame_count >= 2,
        "must deliver both vehicles' initial snapshot records (seen_v1={seen_v1}, seen_v2={seen_v2}, frames={frame_count})"
    );
    assert_eq!(observed_v1, Some(IpcLinkTier::MeshHighRate));
    assert_eq!(observed_v2, Some(IpcLinkTier::Unavailable));

    // 2. Ground concurrent traffic: while bbops is not yet reading, send 300 rejected velocity
    //    frames interleaved with flipping BOTH vehicle tiers -> latest watch LinkState deltas MUST
    //    still be delivered alongside the CmdReject replies!
    let now_g = MonotonicClock::host_monotonic().now_us();
    for _ in 0..300 {
        let _ = write_ipc_frame(
            &mut bbops,
            &IpcFrame::TeleopVelocity {
                sysid: 2, // Unavailable -> produces immediate CmdReject on the writer loop
                created_mono_us: now_g,
                deadline_mono_us: now_g + 200_000,
                frame: VEL_FRAME_LOCAL_NED,
                vx_m_s: 1.0,
                vy_m_s: 0.0,
                vz_m_s: 0.0,
                yaw_rate_rad_s: 0.0,
            },
        )
        .await;
    }
    tokio::time::sleep(Duration::from_millis(40)).await;
    assert!(ground.set_vehicle_tier(1, IpcLinkTier::Unavailable).await);
    assert!(ground.set_vehicle_tier(2, IpcLinkTier::MeshHighRate).await);

    let drain_deadline = std::time::Instant::now() + Duration::from_secs(3);
    while std::time::Instant::now() < drain_deadline
        && (observed_v1 != Some(IpcLinkTier::Unavailable)
            || observed_v2 != Some(IpcLinkTier::MeshHighRate))
    {
        if let Ok(Ok(frame)) = tokio::time::timeout(
            Duration::from_millis(200),
            read_ipc_frame(&mut bbops, IpcRole::GroundClient),
        )
        .await
            && let IpcFrame::LinkState {
                dest_hash,
                link_tier,
            } = frame
        {
            if dest_hash == v1_hash {
                observed_v1 = Some(link_tier);
            } else if dest_hash == v2_hash {
                observed_v2 = Some(link_tier);
            }
        }
    }
    assert_eq!(
        observed_v1,
        Some(IpcLinkTier::Unavailable),
        "ground LinkState v1=Unavailable must arrive across concurrent CmdReject traffic"
    );
    assert_eq!(
        observed_v2,
        Some(IpcLinkTier::MeshHighRate),
        "ground LinkState v2=MeshHighRate must arrive across concurrent CmdReject traffic"
    );

    // 3. Vehicle: connect bbnav, mutate tier during snapshot write AND across rapid flips ->
    //    latest LinkState MUST always be delivered!
    let vehicle = start_vehicle_daemon(VehicleDaemonConfig {
        vehicle_route: r1,
        local_key: v1_key.clone(),
        udp_bind: "127.0.0.1:0".parse().unwrap(),
        ground_peer: RfPeerConfig {
            dest_hash: g_hash,
            pubkey: g_key.verifying_key_bytes(),
            udp_addr: "127.0.0.1:9".parse().unwrap(),
        },
        vehicle_ipc_path: Some(v_sock.clone()),
        authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
        initial_link_tier: IpcLinkTier::Unavailable,
        clock: MonotonicClock::host_monotonic(),
    })
    .await
    .unwrap();

    let mut bbnav = connect_ipc_client(
        &v_sock,
        IpcRole::VehicleClient,
        &bbnav_key,
        &v1_key.verifying_key_bytes(),
    )
    .await
    .unwrap();
    vehicle.set_link_tier(IpcLinkTier::MeshHighRate);

    let mut v_latest = None;
    let v_deadline = std::time::Instant::now() + Duration::from_secs(2);
    while std::time::Instant::now() < v_deadline && v_latest != Some(IpcLinkTier::MeshHighRate) {
        if let Ok(Ok(IpcFrame::LinkState {
            dest_hash,
            link_tier,
        })) = tokio::time::timeout(
            Duration::from_millis(200),
            read_ipc_frame(&mut bbnav, IpcRole::VehicleClient),
        )
        .await
        {
            assert_eq!(dest_hash, v1_hash);
            v_latest = Some(link_tier);
        }
    }
    assert_eq!(v_latest, Some(IpcLinkTier::MeshHighRate));

    // Rapid flip sequence while unread -> coalesced final Unavailable MUST arrive!
    vehicle.set_link_tier(IpcLinkTier::Unavailable);
    vehicle.set_link_tier(IpcLinkTier::MeshHighRate);
    vehicle.set_link_tier(IpcLinkTier::Unavailable);
    let v_deadline2 = std::time::Instant::now() + Duration::from_secs(2);
    while std::time::Instant::now() < v_deadline2 && v_latest != Some(IpcLinkTier::Unavailable) {
        if let Ok(Ok(IpcFrame::LinkState { link_tier, .. })) = tokio::time::timeout(
            Duration::from_millis(200),
            read_ipc_frame(&mut bbnav, IpcRole::VehicleClient),
        )
        .await
        {
            v_latest = Some(link_tier);
        }
    }
    assert_eq!(
        v_latest,
        Some(IpcLinkTier::Unavailable),
        "vehicle LinkState watch must coalesce rapid flips and deliver latest Unavailable"
    );

    drop(bbops);
    drop(bbnav);
    vehicle.stop().await;
    ground.stop().await;
    let _ = std::fs::remove_dir_all(&dir);
}
