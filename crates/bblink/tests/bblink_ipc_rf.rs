// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::HashMap;
use std::time::Duration;

use bblink::daemon::{
    GroundDaemonConfig, MonotonicClock, RfPeerConfig, VehicleDaemonConfig, bind_unix_0600,
    connect_ipc_client, read_ipc_frame, server_handshake, start_ground_daemon,
    start_vehicle_daemon, write_ipc_frame,
};
use bblink::fragment::{
    CopReassembler, DecodedCopRf, ENCRYPTED_MDU, FRAG_CHUNK_LEN, FRAG_HEADER_LEN, FragmentError,
    MAX_GLOBAL_REASSEMBLIES, REASSEMBLY_TIMEOUT_US, RF_KIND_FRAG_P1, RF_KIND_FRAG_P2,
    RF_KIND_SINGLE_P2, decode_cop_rf_frame, encode_cop_rf_frames_with_id,
};
use bblink::ipc::{
    CH_CONTROL, CH_COP_SYNC, CH_UXS, COP_ENVELOPE, COP_LINK_STATE_KEY, CTRL_CMD_REJECT,
    CTRL_LINK_STATE, CmdRejectReason, CopPriority, FLAG_COP_P1, FLAG_COP_P2, FLAG_NONE,
    IPC_HEADER_LEN, IPC_VERSION, IpcFrame, IpcFrameError, IpcLinkTier, IpcRole, RedactedSigningKey,
    SupervisoryCommand, UXS_SUPERVISORY_CMD, UXS_TELEMETRY, UXS_TELEOP_VELOCITY,
    VEL_FRAME_BODY_NED, VEL_FRAME_LOCAL_NED, decode_ipc_frame, encode_ipc_frame, sign_client_auth,
    sign_server_challenge, verify_client_auth, verify_server_challenge,
};
use bblink::rf::{
    PeerClockBound, RF_COMPLETE_DATAGRAM_OVERHEAD, RF_OUTER_OVERHEAD, RfEnvelopeError,
    RfPeerSession, TrafficClass, UxsRfMsg, decode_rf_envelope, encode_rf_envelope,
};
use bblink::scheduler::{
    GroundScheduler, P1_MAX_GLOBAL, P1_MAX_PER_PEER, P2_MAX_GLOBAL, RadioAdmission, RouteTable,
    ScheduledRfTx, VehicleRoute,
};
use bbwire::VehicleDomain;

fn key_from_byte(seed: u8) -> RedactedSigningKey {
    RedactedSigningKey::from_bytes(&[seed; 32])
}

fn make_mavlink_heartbeat(sysid: u8) -> Vec<u8> {
    // Valid 21-byte unsigned MAVLink v2 frame (12 header+crc + 9 payload bytes).
    let mut frame = vec![0u8; 21];
    frame[0] = 0xFD;
    frame[1] = 9;
    frame[2] = 0x00;
    frame[3] = 0x00;
    frame[4] = 1;
    frame[5] = sysid;
    frame[6] = 1;
    frame
}

// spec: bblink-ipc / Normative IPC wire table — Control handshake (ch=0xFF, 0x01..0x04)
// spec: bblink-ipc / Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
// spec: bblink-ipc / Normative IPC wire table — UxsTelemetry and TeleopVelocity (ch=0x00)
// spec: bblink-ipc / Normative IPC wire table — Channel 1 CopEnvelope (ch=0x01, type=0x01)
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

    let ls = IpcFrame::LinkState {
        dest_hash: [0xAB; 16],
        link_tier: IpcLinkTier::MeshHighRate,
        pli_suppressed: false,
        max_cop_payload: 4096,
        cop_budget_bps: 120_000,
    };
    let ls_bytes = encode_ipc_frame(&ls).unwrap();
    assert_eq!(ls_bytes.len(), IPC_HEADER_LEN + 24);
    assert_eq!(
        &ls_bytes[0..6],
        &[1, CH_CONTROL, CTRL_LINK_STATE, FLAG_NONE, 24, 0]
    );
    assert_eq!(&ls_bytes[6..22], &[0xAB; 16]);
    assert_eq!(ls_bytes[22], 2);
    assert_eq!(ls_bytes[23], 0);
    assert_eq!(u16::from_le_bytes([ls_bytes[24], ls_bytes[25]]), 4096);
    assert_eq!(
        u32::from_le_bytes(ls_bytes[26..30].try_into().unwrap()),
        120_000
    );
    // Vehicle bblink -> bbnav LinkState direction allowed; bbnav -> vehicle bblink forbidden.
    assert_eq!(
        decode_ipc_frame(IpcRole::VehicleClient, &ls_bytes).unwrap(),
        ls
    );
    assert!(matches!(
        decode_ipc_frame(IpcRole::VehicleServer, &ls_bytes),
        Err(IpcFrameError::WrongDirection { .. })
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

    // COP envelope P1/P2 flags byte 3 parity.
    let cop = IpcFrame::CopEnvelope {
        priority: CopPriority::P2,
        peer_dest_hash: [0x55; 16],
        payload: vec![1, 2, 3, 4],
    };
    let cop_bytes = encode_ipc_frame(&cop).unwrap();
    assert_eq!(
        &cop_bytes[0..6],
        &[1, CH_COP_SYNC, COP_ENVELOPE, FLAG_COP_P2, 20, 0]
    );
    assert_eq!(
        decode_ipc_frame(IpcRole::GroundServer, &cop_bytes).unwrap(),
        cop
    );

    // Structural errors: bad version, bad flags, payload > 4112.
    let mut bad_ver = ls_bytes.clone();
    bad_ver[0] = 2;
    assert!(matches!(
        decode_ipc_frame(IpcRole::GroundClient, &bad_ver),
        Err(IpcFrameError::UnsupportedVersion(2))
    ));
    let mut bad_flags = ls_bytes.clone();
    bad_flags[3] = FLAG_COP_P1;
    assert!(matches!(
        decode_ipc_frame(IpcRole::GroundClient, &bad_flags),
        Err(IpcFrameError::InvalidFlags { .. })
    ));
    let mut too_big = [1, CH_COP_SYNC, COP_ENVELOPE, FLAG_COP_P1, 0x11, 0x10]; // 4113
    assert!(matches!(
        bblink::ipc::decode_header(&too_big),
        Err(IpcFrameError::PayloadTooLarge(4113))
    ));
    too_big[4] = 0x10; // 4112 exact cap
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

    // Exhaustive MAVLink v2 framing checks in validate_uxs_mavlink_v2.
    assert!(bblink::ipc::validate_uxs_mavlink_v2(&hb, 1));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb, 0));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb, 255));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(
        &make_mavlink_heartbeat(0),
        0
    ));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(
        &make_mavlink_heartbeat(255),
        255
    ));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb, 2));
    // Signed MAVLink v2 (incompat_flags = 0x01 adds 13-byte signature).
    let mut signed_hb = vec![0u8; 12 + 9 + 13];
    signed_hb[0] = 0xFD;
    signed_hb[1] = 9;
    signed_hb[2] = 0x01;
    signed_hb[5] = 1;
    assert!(bblink::ipc::validate_uxs_mavlink_v2(&signed_hb, 1));
    // Unsupported incompat flag.
    let mut bad_incompat = signed_hb.clone();
    bad_incompat[2] = 0x02;
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&bad_incompat, 1));
    // Wrong magic.
    let mut bad_magic = hb.clone();
    bad_magic[0] = 0xFE;
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&bad_magic, 1));
    // Truncated / length mismatch / too short / too long.
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb[..11], 1));
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&hb[..12], 1));
    let mut extra = hb.clone();
    extra.push(0);
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&extra, 1));
    let mut max_frame = vec![0u8; 280];
    max_frame[0] = 0xFD;
    max_frame[1] = 255;
    max_frame[2] = 0x01;
    max_frame[5] = 1;
    assert!(bblink::ipc::validate_uxs_mavlink_v2(&max_frame, 1));
    max_frame.push(0);
    assert!(!bblink::ipc::validate_uxs_mavlink_v2(&max_frame, 1));
}

// spec: bblink-ipc / Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
// spec: bblink-ipc / Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)
// spec: bblink-ipc / Single-slot stop cancellation and observable CmdReject refusal
// spec: bblink-ipc / Individually unique static vehicle routes and explicit COP peers
// spec: bblink-ipc / Creation-time monotonic deadlines and total RF lifetime conversion
// spec: bblink-ipc / Full per-key initial LinkState snapshot and two-sided COP suppression
#[test]
fn scheduler_literal_cmd_rejects_domain_gating_stop_cancellation_and_deadlines() {
    // Route uniqueness fails closed.
    let dup_sysid = RouteTable::new(
        &[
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
        ],
        &[],
    );
    assert!(dup_sysid.is_err());
    let zero_route = RouteTable::new(
        &[VehicleRoute {
            sysid: 1,
            dest_hash: COP_LINK_STATE_KEY,
            domain: VehicleDomain::Rover,
        }],
        &[],
    );
    assert!(zero_route.is_err());

    let routes = RouteTable::new(
        &[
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
        ],
        &[[0xAA; 16]],
    )
    .unwrap();
    let mut init_tiers = HashMap::new();
    init_tiers.insert(1, IpcLinkTier::MeshHighRate);
    init_tiers.insert(2, IpcLinkTier::MeshHighRate);
    let mut sched = GroundScheduler::new(routes, IpcLinkTier::MeshSupervisory, &init_tiers, 1_000);

    // Initial snapshot ordering: [0;16] first (LoRa -> pli_suppressed=1), then sysid=1, sysid=2.
    let snap = sched.initial_link_state_snapshot();
    assert_eq!(snap.len(), 3);
    assert!(matches!(
        snap[0],
        IpcFrame::LinkState {
            dest_hash: COP_LINK_STATE_KEY,
            link_tier: IpcLinkTier::MeshSupervisory,
            pli_suppressed: true,
            max_cop_payload: 382,
            ..
        }
    ));
    assert!(matches!(
        snap[1],
        IpcFrame::LinkState {
            dest_hash,
            link_tier: IpcLinkTier::MeshHighRate,
            pli_suppressed: false,
            max_cop_payload: 0,
            cop_budget_bps: 0,
        } if dest_hash == [0x11; 16]
    ));
    assert!(matches!(
        snap[2],
        IpcFrame::LinkState {
            dest_hash,
            ..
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
    let adm = RadioAdmission {
        t_next_p0_us: Some(5_000_000),
        bitrate_bps: Some(1_000_000),
        per_packet_overhead_us: Some(100),
    };
    let tx1 = sched
        .pop_next_tx(1_001_000, adm, RF_COMPLETE_DATAGRAM_OVERHEAD)
        .unwrap();
    assert!(
        matches!(tx1, ScheduledRfTx::UxsSupervisory { sysid: 1, payload, .. } if u16::from_le_bytes([payload[1], payload[2]]) == 1)
    );
    // Pop sysid=2 Disarm at 1_001_401 -> 999 us left -> floored to 0 -> dropped!
    assert!(
        sched
            .pop_next_tx(1_001_401, adm, RF_COMPLETE_DATAGRAM_OVERHEAD)
            .is_none()
    );

    // Ground Walk transition invalidates queued pre-entry velocity across Walk -> Stand -> Walk!
    assert!(
        sched
            .enqueue_supervisory(2, 10_000, 1_010_000, 8, 0.0, 10_000)
            .is_ok()
    );
    let _ = sched.pop_next_tx(10_000, adm, RF_COMPLETE_DATAGRAM_OVERHEAD);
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
    let _ = sched.pop_next_tx(11_000, adm, RF_COMPLETE_DATAGRAM_OVERHEAD);
    // Re-enter Walk at 12_000.
    assert!(
        sched
            .enqueue_supervisory(2, 12_000, 1_012_000, 8, 0.0, 12_000)
            .is_ok()
    );
    let _ = sched.pop_next_tx(12_000, adm, RF_COMPLETE_DATAGRAM_OVERHEAD);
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
}

// spec: bblink-ipc / Bounded P1/P2 queues with silent COP eviction
// spec: bblink-ipc / Reserved P0 service admission across shared radios
// spec: bblink-ipc / Distinct RF kind bytes and HaLow 370 B restart-safe fragmentation
// spec: bblink-ipc / Restart-safe sender+ID reassembly, session invalidation, and cutover discard
#[test]
fn cop_queues_reserved_p0_full_datagram_admission_and_restart_safe_fragmentation() {
    let mut peers = Vec::new();
    for i in 1u8..=20 {
        peers.push([i; 16]);
    }
    let routes = RouteTable::new(
        &[VehicleRoute {
            sysid: 1,
            dest_hash: [0xF1; 16],
            domain: VehicleDomain::Biped,
        }],
        &peers,
    )
    .unwrap();
    let mut sched = GroundScheduler::new(routes, IpcLinkTier::MeshHighRate, &HashMap::new(), 0);

    // P1 per-peer cap (4) and global cap (16).
    for k in 0..6u8 {
        sched.enqueue_cop(CopPriority::P1, [1; 16], vec![k; 10], u64::from(k));
    }
    assert_eq!(sched.p1_len(), P1_MAX_PER_PEER);
    for p in 2u8..=18 {
        sched.enqueue_cop(CopPriority::P1, [p; 16], vec![p; 10], 100 + u64::from(p));
    }
    assert_eq!(sched.p1_len(), P1_MAX_GLOBAL);

    // P2 global cap (16), latest-wins per peer.
    for p in 1u8..=19 {
        sched.enqueue_cop(CopPriority::P2, [p; 16], vec![p; 10], 200 + u64::from(p));
    }
    assert_eq!(sched.p2_len(), P2_MAX_GLOBAL);

    // Empty-P0 900 ms LoRa reservation accounting for COMPLETE datagram bytes!
    // Suppose 10_000 bps radio, 0 overhead: 100 B inner + 152 B outer = 252 B -> 201_600 us!
    // At 900_000 us with t_next_p0 = 1_000_000 us, 900_000 + 201_600 > 1_000_000 -> deferred!
    // Even if inner 100 B alone (80_000 us) would fit, complete datagram (201_600 us) does NOT!
    let routes2 = RouteTable::new(
        &[VehicleRoute {
            sysid: 1,
            dest_hash: [0xF1; 16],
            domain: VehicleDomain::Rover,
        }],
        &[[0xAA; 16]],
    )
    .unwrap();
    let mut s2 = GroundScheduler::new(routes2, IpcLinkTier::MeshSupervisory, &HashMap::new(), 0);
    s2.enqueue_cop(CopPriority::P1, [0xAA; 16], vec![0x42; 100], 0);
    let tight_adm = RadioAdmission {
        t_next_p0_us: Some(1_000_000),
        bitrate_bps: Some(10_000),
        per_packet_overhead_us: Some(0),
    };
    assert!(
        s2.pop_next_tx(900_000, tight_adm, RF_COMPLETE_DATAGRAM_OVERHEAD)
            .is_none()
    );
    // Unknown reservation or bitrate also refuses admission.
    assert!(
        s2.pop_next_tx(
            0,
            RadioAdmission {
                t_next_p0_us: None,
                bitrate_bps: Some(10_000),
                per_packet_overhead_us: Some(0),
            },
            RF_COMPLETE_DATAGRAM_OVERHEAD,
        )
        .is_none()
    );
    // At 700_000 us, 700_000 + 202_400 <= 1_000_000 -> admitted!
    let tx = s2.pop_next_tx(700_000, tight_adm, RF_COMPLETE_DATAGRAM_OVERHEAD);
    assert!(matches!(tx, Some(ScheduledRfTx::CopFrame { .. })));

    // 4096 B splits into 12 fragments (11x370 + 26) all <= 383 B ENCRYPTED_MDU; 383 B -> 2 (370 + 13).
    let obj_4096: Vec<u8> = (0..4096).map(|i| (i % 251) as u8).collect();
    let frags_4096 = encode_cop_rf_frames_with_id(
        CopPriority::P1,
        IpcLinkTier::MeshHighRate,
        &obj_4096,
        0xDEAD_BEEF_CAFE_0001,
    )
    .unwrap();
    assert_eq!(frags_4096.len(), 12);
    for (idx, f) in frags_4096.iter().enumerate() {
        assert!(f.len() <= ENCRYPTED_MDU);
        if idx < 11 {
            assert_eq!(f.len(), FRAG_HEADER_LEN + FRAG_CHUNK_LEN);
        } else {
            assert_eq!(f.len(), FRAG_HEADER_LEN + 26);
        }
    }
    assert!(matches!(
        encode_cop_rf_frames_with_id(CopPriority::P1, IpcLinkTier::MeshSupervisory, &[1; 383], 1),
        Err(FragmentError::LoRaPayloadExceedsSinglePacket(383))
    ));
    assert!(matches!(
        decode_cop_rf_frame(&[RF_KIND_FRAG_P1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 0x7F, 0x01, 1]),
        Err(FragmentError::ZeroMsgId)
    ));
    // Single COP boundary: len=1 empty fails, len=2 (1 B payload) succeeds.
    assert!(matches!(
        decode_cop_rf_frame(&[bblink::fragment::RF_KIND_SINGLE_P1]),
        Err(FragmentError::EmptyPayload)
    ));
    assert!(matches!(
        decode_cop_rf_frame(&[bblink::fragment::RF_KIND_SINGLE_P1, 0xAB]),
        Ok(DecodedCopRf::Single {
            priority: CopPriority::P1,
            payload: &[0xAB]
        })
    ));
    // Fragment total_len boundaries: <= 382 rejected; < (frag_total-1)*370+1 rejected;
    // > frag_total*370 rejected; exact min and exact max accepted.
    let mk_frag = |frag_idx: u8, frag_total: u8, total_len: u16, chunk_len: usize| {
        let mut f = vec![0u8; FRAG_HEADER_LEN + chunk_len];
        f[0] = RF_KIND_FRAG_P1;
        f[1..9].copy_from_slice(&1u64.to_le_bytes());
        f[9] = frag_idx;
        f[10] = frag_total;
        f[11..13].copy_from_slice(&total_len.to_le_bytes());
        f
    };
    assert!(matches!(
        decode_cop_rf_frame(&mk_frag(0, 2, 382, 370)),
        Err(FragmentError::InvalidTotalLen {
            total_len: 382,
            frag_total: 2
        })
    ));
    assert!(decode_cop_rf_frame(&mk_frag(0, 2, 383, 370)).is_ok());
    assert!(decode_cop_rf_frame(&mk_frag(1, 2, 740, 370)).is_ok());
    assert!(matches!(
        decode_cop_rf_frame(&mk_frag(0, 2, 741, 370)),
        Err(FragmentError::InvalidTotalLen {
            total_len: 741,
            frag_total: 2
        })
    ));
    assert!(matches!(
        decode_cop_rf_frame(&mk_frag(0, 3, 740, 370)),
        Err(FragmentError::InvalidTotalLen {
            total_len: 740,
            frag_total: 3
        })
    ));
    assert!(decode_cop_rf_frame(&mk_frag(0, 3, 741, 370)).is_ok());
    assert!(decode_cop_rf_frame(&mk_frag(2, 3, 741, 1)).is_ok());
    assert!(matches!(
        decode_cop_rf_frame(&mk_frag(2, 3, 741, 2)),
        Err(FragmentError::InvalidChunkLen {
            got: 2,
            expected: 1
        })
    ));

    // Restart after cutover never stitches fragments of two 383 B objects for 0x11 or 0x12.
    for (prio, kind) in [
        (CopPriority::P1, RF_KIND_FRAG_P1),
        (CopPriority::P2, RF_KIND_FRAG_P2),
    ] {
        let mut reasm = CopReassembler::new();
        let sender = [0x77; 16];
        let a: Vec<u8> = vec![0xAA; 383];
        let b: Vec<u8> = vec![0xBB; 383];
        let c: Vec<u8> = vec![0xCC; 383];
        let fa = encode_cop_rf_frames_with_id(prio, IpcLinkTier::MeshHighRate, &a, 101).unwrap();
        let fb = encode_cop_rf_frames_with_id(prio, IpcLinkTier::MeshHighRate, &b, 202).unwrap();
        let fc = encode_cop_rf_frames_with_id(prio, IpcLinkTier::MeshHighRate, &c, 303).unwrap();
        assert_eq!(fa[0][0], kind);
        assert_eq!(fa.len(), 2);
        assert!(reasm.ingest(sender, &fa[0], 1_000).unwrap().is_none());
        // Competing B[1] before expiry drops without stitching!
        assert!(reasm.ingest(sender, &fb[1], 2_000).unwrap().is_none());
        // Session invalidation clears A; B[1] alone never completes; intact C completes bit-exact.
        reasm.invalidate_sender(&sender);
        assert!(reasm.ingest(sender, &fb[1], 3_000).unwrap().is_none());
        // Expiry at 10_000 ms clears stalled B[1].
        assert!(
            reasm
                .ingest(sender, &fc[0], 3_000 + REASSEMBLY_TIMEOUT_US)
                .unwrap()
                .is_none()
        );
        let done = reasm
            .ingest(sender, &fc[1], 3_000 + REASSEMBLY_TIMEOUT_US + 10)
            .unwrap()
            .unwrap();
        assert_eq!(done.payload, c);
        assert_eq!(done.priority, prio);
    }

    // 9th concurrent sender drops at global cap (8).
    let mut reasm = CopReassembler::new();
    let f = encode_cop_rf_frames_with_id(CopPriority::P1, IpcLinkTier::MeshHighRate, &[1; 383], 99)
        .unwrap();
    for s in 1u8..=9 {
        let _ = reasm.ingest([s; 16], &f[0], 100);
    }
    assert_eq!(reasm.active_count(), MAX_GLOBAL_REASSEMBLIES);
}

// spec: bblink-ipc / Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
#[test]
fn rf_envelope_both_0x02_classes_responder_nonce_session_and_causal_clock_bounds() {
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

    // Both 0x02 traffic classes dispatch unambiguously BEFORE decoding!
    let mut vel_inner = [0u8; 20];
    vel_inner[0] = UXS_TELEOP_VELOCITY;
    vel_inner[1..3].copy_from_slice(&200u16.to_le_bytes());
    vel_inner[3] = VEL_FRAME_BODY_NED;
    let vel_env = ground
        .build_active_envelope(TrafficClass::UxsC2, 10_000, vel_inner.to_vec())
        .unwrap();
    let cop_p2_inner = vec![RF_KIND_SINGLE_P2, 0xDE, 0xAD, 0xBE, 0xEF];
    let cop_env = ground
        .build_active_envelope(TrafficClass::CopSync, 10_100, cop_p2_inner.clone())
        .unwrap();
    assert_eq!(vel_env.inner_payload[0], 0x02);
    assert_eq!(cop_env.inner_payload[0], 0x02);

    let vel_wire = encode_rf_envelope(g_key.inner(), &vel_env).unwrap();
    let cop_wire = encode_rf_envelope(g_key.inner(), &cop_env).unwrap();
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

    let cop_rx = decode_rf_envelope(&cop_wire, |_| Some(g_key.verifying_key_bytes())).unwrap();
    assert_eq!(cop_rx.traffic_class, TrafficClass::CopSync);
    assert!(vehicle.accept_data_envelope(&cop_rx));
    assert!(matches!(
        decode_cop_rf_frame(&cop_rx.inner_payload),
        Ok(DecodedCopRf::Single { priority: CopPriority::P2, payload }) if payload == [0xDE, 0xAD, 0xBE, 0xEF]
    ));

    // Tampered traffic_class fails Ed25519 verification before decoding!
    let mut tampered = vel_wire.clone();
    tampered[1] = TrafficClass::CopSync as u8;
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

    let listener = bind_unix_0600(&sock).unwrap();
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
    let g_probe = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let v_probe = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let g_addr = g_probe.local_addr().unwrap();
    let v_addr = v_probe.local_addr().unwrap();
    drop(g_probe);
    drop(v_probe);

    let route = VehicleRoute {
        sysid: 1,
        dest_hash: v_hash,
        domain: VehicleDomain::Biped,
    };
    let mut init_tiers = HashMap::new();
    init_tiers.insert(1, IpcLinkTier::MeshHighRate);

    let ground = start_ground_daemon(GroundDaemonConfig {
        local_dest_hash: g_hash,
        local_key: g_key.clone(),
        udp_bind: g_addr,
        ground_ipc_path: Some(ground_sock.clone()),
        authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
        vehicles: vec![route],
        cop_peers: vec![v_hash],
        rf_peers: vec![RfPeerConfig {
            dest_hash: v_hash,
            pubkey: v_key.verifying_key_bytes(),
            udp_addr: v_addr,
        }],
        initial_cop_tier: IpcLinkTier::MeshHighRate,
        initial_vehicle_tiers: init_tiers,
        clock: g_clock,
        test_tx_delay_ms: 0,
    })
    .await
    .unwrap();

    let mut vehicle = start_vehicle_daemon(VehicleDaemonConfig {
        vehicle_route: route,
        local_key: v_key.clone(),
        udp_bind: v_addr,
        ground_peer: RfPeerConfig {
            dest_hash: g_hash,
            pubkey: g_key.verifying_key_bytes(),
            udp_addr: ground.udp_addr(),
        },
        vehicle_ipc_path: Some(vehicle_sock.clone()),
        authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
        initial_link_tier: IpcLinkTier::MeshHighRate,
        clock: v_clock,
    })
    .await
    .unwrap();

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

    // Drain initial 2-record LinkState snapshot on both sides.
    for _ in 0..2 {
        assert!(matches!(
            read_ipc_frame(&mut bbops, IpcRole::GroundClient)
                .await
                .unwrap(),
            IpcFrame::LinkState { .. }
        ));
        assert!(matches!(
            read_ipc_frame(&mut bbnav, IpcRole::VehicleClient)
                .await
                .unwrap(),
            IpcFrame::LinkState { .. }
        ));
    }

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

    let g_probe = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let v_probe = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let g_addr = g_probe.local_addr().unwrap();
    let v_addr = v_probe.local_addr().unwrap();
    drop(g_probe);
    drop(v_probe);

    let route = VehicleRoute {
        sysid: 1,
        dest_hash: v_hash,
        domain: VehicleDomain::Rover,
    };
    let mut init_tiers = HashMap::new();
    init_tiers.insert(1, IpcLinkTier::MeshHighRate);

    // Inject 250 ms post-signing flight delay!
    let ground = start_ground_daemon(GroundDaemonConfig {
        local_dest_hash: g_hash,
        local_key: g_key.clone(),
        udp_bind: g_addr,
        ground_ipc_path: Some(ground_sock.clone()),
        authorized_bbops_pubkey: Some(bbops_key.verifying_key_bytes()),
        vehicles: vec![route],
        cop_peers: vec![],
        rf_peers: vec![RfPeerConfig {
            dest_hash: v_hash,
            pubkey: v_key.verifying_key_bytes(),
            udp_addr: v_addr,
        }],
        initial_cop_tier: IpcLinkTier::MeshHighRate,
        initial_vehicle_tiers: init_tiers,
        clock: g_clock,
        test_tx_delay_ms: 250,
    })
    .await
    .unwrap();

    let mut vehicle = start_vehicle_daemon(VehicleDaemonConfig {
        vehicle_route: route,
        local_key: v_key.clone(),
        udp_bind: v_addr,
        ground_peer: RfPeerConfig {
            dest_hash: g_hash,
            pubkey: g_key.verifying_key_bytes(),
            udp_addr: ground.udp_addr(),
        },
        vehicle_ipc_path: Some(vehicle_sock.clone()),
        authorized_bbnav_pubkey: Some(bbnav_key.verifying_key_bytes()),
        initial_link_tier: IpcLinkTier::MeshHighRate,
        clock: v_clock,
    })
    .await
    .unwrap();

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
    for _ in 0..2 {
        let _ = read_ipc_frame(&mut bbops, IpcRole::GroundClient)
            .await
            .unwrap();
        let _ = read_ipc_frame(&mut bbnav, IpcRole::VehicleClient)
            .await
            .unwrap();
    }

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
