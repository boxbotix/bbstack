// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `bbnav sitl` recording, read-only Foxglove WebSocket live view, `/sim/truth_pose`, independent
//! per-sink stall accounting, and atomic startup integration tests (`#107`).

use std::collections::{BTreeMap, BTreeSet};
use std::io::Cursor;
use std::net::SocketAddr;
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use bbnav::mavlink::{CommandLongMsg, HeartbeatMsg, SetPositionTargetLocalNedMsg};
use bbnav::mcap_log::{
    McapRecorder, SimTruthPoseTap, TOPIC_COMMAND, TOPIC_DROPS, TOPIC_HEALTH, TOPIC_TELEMETRY,
    TOPIC_TRUTH_POSE, VehicleTapSubscription, spawn_sitl_live_forwarder, spawn_sitl_mcap_recorder,
};
use bbnav::sitl::{SitlRunConfig, start_sitl};
use bbnav::{
    CompanionTrunkCore, MAV_CMD_NAV_LOITER_UNLIM, MAV_CMD_USER_1, MAV_FRAME_LOCAL_NED,
    MAV_TYPE_GCS, MavlinkFrame, MavlinkMessage, POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
    TrunkTapEvent, encode_frame,
};
use bbsim::{VehicleState, Wgs84Pose};
use bbwire::{
    ControlAuthority, ImuTelemetry, McuTelemetry, ParamLoadStatus, VehicleDomain, WIRE_SCHEMA_HASH,
};
use futures_util::{SinkExt, StreamExt};
use tokio::net::UdpSocket;
use tokio::sync::broadcast;
use tokio_tungstenite::tungstenite::{Message, client::IntoClientRequest};

const WAIT: Duration = Duration::from_secs(5);

struct SitlReadBack {
    schema_count: usize,
    channel_count: usize,
    by_topic: BTreeMap<String, Vec<(u64, u64, serde_json::Value)>>,
    metadata: BTreeMap<String, BTreeMap<String, String>>,
}

/// Independent oracle: decodes an `.mcap` buffer with `mcap` and validates every message against
/// the `jsonschema` schema embedded in its own channel, checking non-decreasing per-channel
/// `log_time`.
fn read_back_sitl(buf: &[u8]) -> SitlReadBack {
    let mut schema_count = 0usize;
    let mut channel_count = 0usize;
    let mut metadata = BTreeMap::new();
    for record in mcap::read::LinearReader::new(buf).unwrap() {
        match record.unwrap() {
            mcap::records::Record::Schema { .. } => schema_count += 1,
            mcap::records::Record::Channel(_) => channel_count += 1,
            mcap::records::Record::Metadata(m) => {
                metadata.insert(m.name, m.metadata);
            }
            _ => {}
        }
    }

    let mut by_topic: BTreeMap<String, Vec<(u64, u64, serde_json::Value)>> = BTreeMap::new();
    let mut validators = BTreeMap::new();
    for msg in mcap::MessageStream::new(buf).unwrap() {
        let msg = msg.unwrap();
        assert_eq!(msg.channel.message_encoding, "json");
        let schema = msg
            .channel
            .schema
            .as_ref()
            .expect("every channel embeds a schema");
        assert_eq!(schema.encoding, "jsonschema");
        let validator = validators.entry(schema.id).or_insert_with(|| {
            let doc: serde_json::Value = serde_json::from_slice(&schema.data).unwrap();
            jsonschema::validator_for(&doc).unwrap()
        });
        let value: serde_json::Value = serde_json::from_slice(&msg.data).unwrap();
        assert!(
            validator.is_valid(&value),
            "topic {} message failed embedded jsonschema: {value}",
            msg.channel.topic
        );
        let entries = by_topic.entry(msg.channel.topic.clone()).or_default();
        if let Some((prev_log, _, _)) = entries.last() {
            assert!(
                msg.log_time >= *prev_log,
                "topic {} log_time moved backwards: {} < {}",
                msg.channel.topic,
                msg.log_time,
                prev_log
            );
        }
        entries.push((msg.log_time, msg.publish_time, value));
    }

    SitlReadBack {
        schema_count,
        channel_count,
        by_topic,
        metadata,
    }
}

async fn foxglove_client(port: u16) -> tokio_tungstenite::WebSocketStream<tokio::net::TcpStream> {
    let stream = tokio::net::TcpStream::connect(("127.0.0.1", port))
        .await
        .unwrap();
    let mut request = format!("ws://127.0.0.1:{port}")
        .into_client_request()
        .unwrap();
    request
        .headers_mut()
        .insert("sec-websocket-protocol", "foxglove.sdk.v1".parse().unwrap());
    tokio_tungstenite::client_async(request, stream)
        .await
        .unwrap()
        .0
}

async fn send_mavlink(sock: &UdpSocket, target: SocketAddr, seq: &mut u8, msg: MavlinkMessage) {
    let frame = MavlinkFrame {
        sequence: *seq,
        system_id: 255,
        component_id: 190,
        message: msg,
    };
    *seq = seq.wrapping_add(1);
    sock.send_to(&encode_frame(&frame).unwrap(), target)
        .await
        .unwrap();
}

// spec: sitl-runner / Opt-in multi-vehicle `.mcap` recording and read-only Foxglove live view on `bbnav sitl`
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn multi_vehicle_sitl_records_mcap_truth_pose_across_blackout_and_streams_readonly_foxglove()
{
    let dir = std::env::temp_dir().join(format!(
        "bbnav-sitl-rec-{}",
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    let mcap_path = dir.join("multi.mcap");

    let cfg = SitlRunConfig {
        vehicles: vec![
            VehicleDomain::Quadcopter,
            VehicleDomain::Rover,
            VehicleDomain::SurfaceBoat,
        ],
        sysid_base: 1,
        mavlink_udp: "127.0.0.1:0".to_string(),
        allow_network_bind: false,
        duration_ms: None,
        mcap_out: Some(mcap_path.clone()),
        foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
    };
    let runner = start_sitl(&cfg).await.unwrap();
    let fg_port = runner.foxglove_port().expect("Foxglove listener bound");
    let udp_addr = runner.local_addr();
    let health_rxs: Vec<_> = (0..3).map(|i| runner.trunk_health(i)).collect();
    let mut rover_obs = runner.observation(1);

    // Connect a real Foxglove WebSocket client and verify read-only serverInfo + all 21 advertised
    // `/sysid/<n>/...` channels with `jsonschema` schemas.
    let mut ws = foxglove_client(fg_port).await;
    let mut saw_server_info = false;
    let mut advertised_channels: BTreeMap<String, (u64, serde_json::Value)> = BTreeMap::new();
    let deadline = tokio::time::Instant::now() + WAIT;
    while (!saw_server_info || advertised_channels.len() < 21)
        && tokio::time::Instant::now() < deadline
    {
        let next = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("Foxglove handshake timed out")
            .expect("Foxglove stream closed")
            .expect("Foxglove frame error");
        if let Message::Text(txt) = next {
            let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
            match v["op"].as_str() {
                Some("serverInfo") => {
                    saw_server_info = true;
                    let caps = v["capabilities"].as_array().unwrap();
                    for forbidden in ["clientPublish", "parameters", "services"] {
                        assert!(
                            !caps.iter().any(|c| c.as_str() == Some(forbidden)),
                            "Foxglove server must be read-only, advertised {forbidden}: {v}"
                        );
                    }
                }
                Some("advertise") => {
                    for ch in v["channels"].as_array().unwrap() {
                        assert_eq!(ch["encoding"], "json");
                        assert_eq!(ch["schemaEncoding"], "jsonschema");
                        let topic = ch["topic"].as_str().unwrap().to_string();
                        let id = ch["id"].as_u64().unwrap();
                        let schema_doc: serde_json::Value =
                            serde_json::from_str(ch["schema"].as_str().unwrap()).unwrap();
                        advertised_channels.insert(topic, (id, schema_doc));
                    }
                }
                _ => {}
            }
        }
    }
    assert!(saw_server_info, "missing Foxglove serverInfo");
    assert_eq!(
        advertised_channels.len(),
        21,
        "expected 3 * 7 advertised channels"
    );

    // Subscribe over Foxglove to both telemetry and truth_pose across all three vehicles.
    let sub_topics = [
        "/sysid/1/mcu/telemetry",
        "/sysid/1/sim/truth_pose",
        "/sysid/2/mcu/telemetry",
        "/sysid/2/sim/truth_pose",
        "/sysid/3/mcu/telemetry",
        "/sysid/3/sim/truth_pose",
    ];
    let mut sub_id_to_topic: BTreeMap<u32, String> = BTreeMap::new();
    let mut sub_entries = Vec::new();
    for (idx, topic) in sub_topics.iter().enumerate() {
        let sub_id = u32::try_from(idx + 1).unwrap();
        let (ch_id, _) = &advertised_channels[*topic];
        sub_id_to_topic.insert(sub_id, (*topic).to_string());
        sub_entries.push(serde_json::json!({"id": sub_id, "channelId": ch_id}));
    }
    ws.send(Message::text(
        serde_json::json!({"op": "subscribe", "subscriptions": sub_entries}).to_string(),
    ))
    .await
    .unwrap();

    // Wait for every vehicle's ClockSync to lock.
    for mut h in health_rxs.iter().cloned() {
        tokio::time::timeout(WAIT, h.wait_for(|snap| snap.clock_locked))
            .await
            .expect("vehicle ClockSync lock timed out")
            .unwrap();
    }

    // Drive MAVLink GCS: heartbeat, arm rover (sysid 2) and command North velocity; inject a
    // 350 ms blackout on quad (sysid 1) and wait for recovery.
    let gcs = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let mut seq = 0u8;
    send_mavlink(
        &gcs,
        udp_addr,
        &mut seq,
        MavlinkMessage::Heartbeat(HeartbeatMsg {
            custom_mode: 0,
            mav_type: MAV_TYPE_GCS,
            autopilot: 0,
            base_mode: 0,
            system_status: 0,
            mavlink_version: 3,
        }),
    )
    .await;
    // Put rover in hold first and wait for CompanionAutonomous authority before raising the
    // synthetic arm switch (#85 neutral companion setpoint arming gate).
    send_mavlink(
        &gcs,
        udp_addr,
        &mut seq,
        MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 2,
            target_component: 1,
            command: MAV_CMD_NAV_LOITER_UNLIM,
            confirmation: 0,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
        }),
    )
    .await;
    tokio::time::timeout(
        WAIT,
        rover_obs.wait_for(|o| o.authority == ControlAuthority::CompanionAutonomous),
    )
    .await
    .expect("rover companion hold authority timed out")
    .unwrap();
    send_mavlink(
        &gcs,
        udp_addr,
        &mut seq,
        MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 2,
            target_component: 1,
            command: MAV_CMD_USER_1,
            confirmation: 0,
            param1: 0.0,
            param2: -1.0,
            param3: 0.0,
            param4: 0.0,
            param5: 1.0,
            param6: 0.0,
            param7: 0.0,
        }),
    )
    .await;
    tokio::time::timeout(WAIT, rover_obs.wait_for(|o| o.armed))
        .await
        .expect("rover arm timed out")
        .unwrap();

    // Trigger a 350 ms blackout on vehicle 1 (Quadcopter).
    send_mavlink(
        &gcs,
        udp_addr,
        &mut seq,
        MavlinkMessage::CommandLong(CommandLongMsg {
            target_system: 1,
            target_component: 1,
            command: MAV_CMD_USER_1,
            confirmation: 0,
            param1: 350.0,
            param2: -1.0,
            param3: 0.0,
            param4: 0.0,
            param5: -1.0,
            param6: 0.0,
            param7: 0.0,
        }),
    )
    .await;

    let mut live_validators: BTreeMap<String, jsonschema::Validator> = BTreeMap::new();
    for topic in sub_topics {
        let (_, schema_doc) = &advertised_channels[topic];
        live_validators.insert(
            topic.to_string(),
            jsonschema::validator_for(schema_doc).unwrap(),
        );
    }

    // Drive rover forward while vehicle 1 rides through the 350 ms blackout and recovers (~550 ms).
    let mut live_seen: BTreeSet<String> = BTreeSet::new();
    for _ in 0..28 {
        send_mavlink(
            &gcs,
            udp_addr,
            &mut seq,
            MavlinkMessage::SetPositionTargetLocalNed(SetPositionTargetLocalNedMsg {
                time_boot_ms: 0,
                target_system: 2,
                target_component: 1,
                coordinate_frame: MAV_FRAME_LOCAL_NED,
                type_mask: POSITION_TARGET_VELOCITY_YAW_RATE_MASK,
                x: 0.0,
                y: 0.0,
                z: 0.0,
                vx: 2.0,
                vy: 0.0,
                vz: 0.0,
                afx: 0.0,
                afy: 0.0,
                afz: 0.0,
                yaw: 0.0,
                yaw_rate: 0.0,
            }),
        )
        .await;
        // Drain incoming Foxglove WebSocket frames alongside driving, validating each topic's
        // live payload against its pre-compiled advertised JSON Schema.
        for _ in 0..32 {
            let Ok(Some(Ok(frame))) =
                tokio::time::timeout(Duration::from_millis(2), ws.next()).await
            else {
                break;
            };
            if let Message::Binary(bin) = frame
                && bin.len() >= 13
                && bin[0] == 1
            {
                let sub_id = u32::from_le_bytes(bin[1..5].try_into().unwrap());
                if let Some(topic) = sub_id_to_topic.get(&sub_id)
                    && !live_seen.contains(topic)
                {
                    let payload: serde_json::Value = serde_json::from_slice(&bin[13..]).unwrap();
                    assert!(
                        live_validators[topic].is_valid(&payload),
                        "live Foxglove {topic} failed schema validation"
                    );
                    live_seen.insert(topic.clone());
                }
            }
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }

    for topic in sub_topics {
        assert!(
            live_seen.contains(topic),
            "Foxglove client did not receive live frames on {topic} (saw {live_seen:?})"
        );
    }

    let _ = ws.close(None).await;
    let report = runner.shutdown_with_report().await;
    assert_eq!(report.mcap_error, None);
    assert_eq!(report.foxglove_error, None);
    let mcap_summary = report.mcap.expect("mcap summary present");
    let fg_summary = report.foxglove.expect("foxglove summary present");
    assert_eq!(mcap_summary.total.dropped, 0);
    assert_eq!(fg_summary.total.dropped, 0);

    // Independent MCAP read-back verification.
    let buf = std::fs::read(&mcap_path).unwrap();
    let rb = read_back_sitl(&buf);
    assert_eq!(rb.schema_count, 7, "7 shared schemas across all 3 vehicles");
    assert_eq!(rb.channel_count, 21, "3 * 7 channels");
    assert!(rb.metadata.contains_key("clock"));

    let expected_domains = ["Quadcopter", "Rover", "SurfaceBoat"];
    for (idx, (sysid, expected_domain)) in (1u8..=3u8).zip(expected_domains).enumerate() {
        let meta = &rb.metadata[&format!("vehicle:{sysid}")];
        assert_eq!(meta["sysid"], sysid.to_string());
        assert_eq!(meta["topic_prefix"], format!("/sysid/{sysid}"));
        assert_eq!(meta["domain"], expected_domain);
        assert_eq!(meta["wire_schema_hash"], format!("{WIRE_SCHEMA_HASH:08x}"));
        assert!(meta.contains_key("peer_build_id"));

        // Exact per-vehicle data accounting (excluding drop reports).
        let final_health = *health_rxs[idx].borrow();
        let telem_msgs = &rb.by_topic[&format!("/sysid/{sysid}{TOPIC_TELEMETRY}")];
        let truth_msgs = &rb.by_topic[&format!("/sysid/{sysid}{TOPIC_TRUTH_POSE}")];
        let cmd_count = rb
            .by_topic
            .get(&format!("/sysid/{sysid}{TOPIC_COMMAND}"))
            .map_or(0, Vec::len);
        assert_eq!(
            u64::try_from(telem_msgs.len()).unwrap(),
            final_health.rx_telemetry_frames
        );
        assert_eq!(
            u64::try_from(cmd_count).unwrap(),
            final_health.tx_commands_sent
        );
        assert_eq!(
            u64::try_from(truth_msgs.len()).unwrap(),
            report.truth_published[idx]
        );
        assert!(!truth_msgs.is_empty());

        let mcap_data_count: u64 = rb
            .by_topic
            .iter()
            .filter(|(t, _)| {
                t.starts_with(&format!("/sysid/{sysid}/")) && !t.ends_with(TOPIC_DROPS)
            })
            .map(|(_, msgs)| u64::try_from(msgs.len()).unwrap())
            .sum();
        let vm = mcap_summary.vehicles[idx];
        assert_eq!(vm.sysid, sysid);
        assert_eq!(vm.data_messages, mcap_data_count);
        assert_eq!(vm.drop_reports, 0);
        assert_eq!(vm.dropped, 0);
        assert_eq!(vm.data_messages + vm.dropped, mcap_data_count);

        let vf = fg_summary.vehicles[idx];
        assert_eq!(vf.sysid, sysid);
        assert_eq!(vf.drop_reports, 0);
        assert_eq!(vf.dropped, 0);
        assert!(vf.data_messages >= report.truth_published[idx]);
    }

    // Vehicle 2 (Rover) advanced North in /sysid/2/sim/truth_pose.
    let rover_truth = &rb.by_topic["/sysid/2/sim/truth_pose"];
    let max_north = rover_truth
        .iter()
        .map(|(_, _, v)| v["pos_ned_m"][0].as_f64().unwrap())
        .fold(0.0_f64, f64::max);
    assert!(
        max_north > 0.3,
        "rover truth pose should show forward motion, max_north={max_north}"
    );
    let first_lat = rover_truth.first().unwrap().2["lat_deg_e7"]
        .as_i64()
        .unwrap();
    let last_lat = rover_truth.last().unwrap().2["lat_deg_e7"]
        .as_i64()
        .unwrap();
    assert!(
        last_lat > first_lat,
        "rover WGS84 latitude should increase moving North: {first_lat} -> {last_lat}"
    );

    // Vehicle 1 (Quadcopter) experienced a >= 250 ms telemetry gap during the 350 ms blackout,
    // while /sysid/1/sim/truth_pose kept emitting continuously every 20 ms right through it!
    let quad_telem = &rb.by_topic["/sysid/1/mcu/telemetry"];
    let (gap_start_ns, gap_end_ns) = quad_telem
        .windows(2)
        .map(|w| (w[0].0, w[1].0))
        .max_by_key(|(a, b)| b.saturating_sub(*a))
        .unwrap();
    assert!(
        gap_end_ns.saturating_sub(gap_start_ns) >= 250_000_000,
        "expected >= 250 ms telemetry gap during 350 ms blackout, got {} ns",
        gap_end_ns.saturating_sub(gap_start_ns)
    );
    let quad_truth = &rb.by_topic["/sysid/1/sim/truth_pose"];
    let truth_during_blackout = quad_truth
        .iter()
        .filter(|(log_ns, _, _)| *log_ns > gap_start_ns && *log_ns < gap_end_ns)
        .count();
    assert!(
        truth_during_blackout >= 10,
        "expected >= 10 truth_pose samples at 50 Hz during 350 ms blackout, got {truth_during_blackout}"
    );
    // Truth pose publish_time steps by exact 20 ms (20_000_000 ns) on the shared SITL clock.
    for w in quad_truth.windows(2) {
        assert_eq!(w[1].1 - w[0].1, 20_000_000);
    }

    // Verify locked `/sysid/3/mcu/telemetry` publish_time aligns with `/sysid/3/sim/truth_pose`
    // publish_time on the shared SITL clock (catching sign or offset bugs against the 3 s MCU offset).
    let boat_telem = &rb.by_topic["/sysid/3/mcu/telemetry"];
    let boat_truth = &rb.by_topic["/sysid/3/sim/truth_pose"];
    let locked_telem = boat_telem
        .iter()
        .find(|(_, _, v)| !v["clock_offset_us"].is_null())
        .expect("boat ClockSync locked telemetry present");
    let locked_mcu_us = locked_telem.2["uptime_us"].as_u64().unwrap();
    let nearest_truth = boat_truth
        .iter()
        .min_by_key(|(_, _, v)| v["mcu_us"].as_u64().unwrap().abs_diff(locked_mcu_us))
        .expect("boat truth pose present");
    let expected_diff_ns = nearest_truth.2["mcu_us"]
        .as_u64()
        .unwrap()
        .abs_diff(locked_mcu_us)
        * 1_000;
    let actual_diff_ns = locked_telem.1.abs_diff(nearest_truth.1);
    assert!(
        actual_diff_ns.abs_diff(expected_diff_ns) <= 10_000_000,
        "locked telemetry publish_time ({}) and truth publish_time ({}) diverged by {} ns vs {} ns expected",
        locked_telem.1,
        nearest_truth.1,
        actual_diff_ns,
        expected_diff_ns
    );

    std::fs::remove_dir_all(&dir).unwrap();
}

// spec: sitl-runner / Opt-in multi-vehicle `.mcap` recording and read-only Foxglove live view on `bbnav sitl`
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn occupied_ports_and_existing_mcap_fail_atomically_and_allow_retry() {
    let dir = std::env::temp_dir().join(format!(
        "bbnav-sitl-atomic-{}",
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    let fresh = dir.join("fresh.mcap");
    let existing = dir.join("existing.mcap");
    std::fs::write(&existing, b"earlier sitl log").unwrap();

    // 1. Occupied --mavlink-udp fails without creating fresh.mcap.
    let occupied_udp = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let cfg_udp = SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover],
        mavlink_udp: occupied_udp.local_addr().unwrap().to_string(),
        mcap_out: Some(fresh.clone()),
        ..SitlRunConfig::default()
    };
    assert!(start_sitl(&cfg_udp).await.is_err());
    assert!(
        !fresh.exists(),
        "occupied UDP bind left {}",
        fresh.display()
    );
    drop(occupied_udp);

    // 2. Occupied --foxglove-listen fails without creating fresh.mcap.
    let occupied_tcp = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let cfg_fg = SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover],
        mavlink_udp: "127.0.0.1:0".to_string(),
        mcap_out: Some(fresh.clone()),
        foxglove_listen: Some(occupied_tcp.local_addr().unwrap()),
        ..SitlRunConfig::default()
    };
    assert!(start_sitl(&cfg_fg).await.is_err());
    assert!(
        !fresh.exists(),
        "occupied Foxglove bind left {}",
        fresh.display()
    );
    drop(occupied_tcp);

    // 3. Existing --mcap-out fails without truncating existing bytes.
    let cfg_existing = SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover],
        mavlink_udp: "127.0.0.1:0".to_string(),
        mcap_out: Some(existing.clone()),
        foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
        ..SitlRunConfig::default()
    };
    assert!(start_sitl(&cfg_existing).await.is_err());
    assert_eq!(std::fs::read(&existing).unwrap(), b"earlier sitl log");

    // 4. Retry on fresh.mcap once ports are available succeeds and finalizes cleanly.
    let cfg_retry = SitlRunConfig {
        vehicles: vec![VehicleDomain::Rover],
        mavlink_udp: "127.0.0.1:0".to_string(),
        mcap_out: Some(fresh.clone()),
        foxglove_listen: Some("127.0.0.1:0".parse().unwrap()),
        ..SitlRunConfig::default()
    };
    let runner = start_sitl(&cfg_retry).await.unwrap();
    tokio::time::sleep(Duration::from_millis(60)).await;
    let report = runner.shutdown_with_report().await;
    assert_eq!(report.mcap_error, None);
    let bytes = std::fs::read(&fresh).unwrap();
    assert!(bytes.starts_with(b"\x89MCAP0\r\n"));
    assert!(bytes.ends_with(b"\x89MCAP0\r\n"));

    std::fs::remove_dir_all(&dir).unwrap();
}

struct BlockingLiveSink {
    id: foxglove::SinkId,
    state: Mutex<BlockingLiveState>,
    cv: Condvar,
}

#[derive(Default)]
struct BlockingLiveState {
    open: bool,
    entered: bool,
    data_by_sysid: BTreeMap<u8, u64>,
    drops_by_sysid: BTreeMap<u8, u64>,
}

impl BlockingLiveSink {
    fn new(open: bool) -> Arc<Self> {
        Arc::new(Self {
            id: foxglove::SinkId::next(),
            state: Mutex::new(BlockingLiveState {
                open,
                ..BlockingLiveState::default()
            }),
            cv: Condvar::new(),
        })
    }

    fn wait_entered(&self) {
        let mut s = self.state.lock().unwrap();
        while !s.entered {
            s = self.cv.wait(s).unwrap();
        }
    }

    fn open(&self) {
        let mut s = self.state.lock().unwrap();
        s.open = true;
        self.cv.notify_all();
    }
}

impl foxglove::Sink for BlockingLiveSink {
    fn id(&self) -> foxglove::SinkId {
        self.id
    }

    fn log(
        &self,
        channel: &foxglove::RawChannel,
        msg: &[u8],
        _metadata: &foxglove::Metadata,
    ) -> Result<(), foxglove::FoxgloveError> {
        let topic = channel.topic();
        let sysid: u8 = topic
            .strip_prefix("/sysid/")
            .and_then(|r| r.split('/').next())
            .and_then(|s| s.parse().ok())
            .unwrap();
        let mut s = self.state.lock().unwrap();
        s.entered = true;
        self.cv.notify_all();
        if topic.ends_with(TOPIC_DROPS) {
            let v: serde_json::Value = serde_json::from_slice(msg).unwrap();
            *s.drops_by_sysid.entry(sysid).or_default() += v["dropped"].as_u64().unwrap();
        } else {
            *s.data_by_sysid.entry(sysid).or_default() += 1;
        }
        while !s.open {
            s = self.cv.wait(s).unwrap();
        }
        Ok(())
    }
}

fn make_telem(uptime_us: u64, domain: VehicleDomain) -> McuTelemetry {
    McuTelemetry {
        uptime_us,
        domain: Some(domain),
        param_status: ParamLoadStatus::Loaded,
        active_authority: ControlAuthority::CompanionTeleop,
        armed: true,
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        imu: ImuTelemetry::Sample {
            sample_mcu_us: uptime_us.saturating_sub(1_000),
            latest_read_ok: true,
            body_rates_rad_s: [0.0, 0.0, 0.0],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 28.0,
        },
        imu_fault_count: 0,
        loop_dt_us: 1_000,
        max_loop_dt_us: 1_050,
        failsafe_count: 0,
        crc_error_count: 0,
        schema_mismatch_count: 0,
    }
}

// spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
#[test]
fn three_interleaved_vehicles_unequal_losses_with_independent_mcap_and_foxglove_stalls() {
    let domains = [
        (1u8, VehicleDomain::Quadcopter, 96u64, 48u64),
        (2u8, VehicleDomain::Rover, 56u64, 32u64),
        (3u8, VehicleDomain::SurfaceBoat, 28u64, 20u64),
    ];

    for stall_mcap in [true, false] {
        let mut trunk_txs = Vec::new();
        let mut truth_txs = Vec::new();
        let mut mcap_subs = Vec::new();
        let mut fg_subs = Vec::new();
        let mut produced = BTreeMap::new();

        for &(sysid, _, _, _) in &domains {
            let (ttx, _) = broadcast::channel::<TrunkTapEvent>(16);
            let (ptx, _) = broadcast::channel::<SimTruthPoseTap>(16);
            mcap_subs.push(VehicleTapSubscription {
                sysid,
                trunk_boot_offset_us: u64::from(sysid) * 10,
                trunk_rx: ttx.subscribe(),
                truth_rx: ptx.subscribe(),
            });
            fg_subs.push(VehicleTapSubscription {
                sysid,
                trunk_boot_offset_us: u64::from(sysid) * 10,
                trunk_rx: ttx.subscribe(),
                truth_rx: ptx.subscribe(),
            });
            trunk_txs.push(ttx);
            truth_txs.push(ptx);
            produced.insert(sysid, 0u64);
        }

        let live_ctx = foxglove::Context::new();
        let live_sink = BlockingLiveSink::new(stall_mcap);
        live_ctx.add_sink(live_sink.clone());
        let fg_thread = spawn_sitl_live_forwarder(&live_ctx, fg_subs).unwrap();

        let recorder =
            McapRecorder::new_sitl(Cursor::new(Vec::new()), &[1, 2, 3], 1_700_000_000_000, 0)
                .unwrap();
        let (mcap_thread, deferred_mcap) = if stall_mcap {
            (None, Some((mcap_subs, recorder)))
        } else {
            (
                Some(spawn_sitl_mcap_recorder(mcap_subs, recorder, |e| {
                    panic!("unexpected mcap write error: {e}")
                })),
                None,
            )
        };

        let health_snap = CompanionTrunkCore::new(200_000, 20_000, 500).snapshot(0);
        let send_trunk = |produced: &mut BTreeMap<u8, u64>, idx: usize, seq: u64| {
            let (sysid, dom, _, _) = domains[idx];
            let offset = u64::from(sysid) * 1_000_000;
            let ev = if seq.is_multiple_of(5) {
                TrunkTapEvent::Health {
                    companion_us: 1_000 + seq * 4_000,
                    health: health_snap,
                }
            } else {
                TrunkTapEvent::Telemetry {
                    rx_companion_us: 1_000 + seq * 4_000,
                    clock_offset_us: Some(i64::try_from(offset).unwrap()),
                    telemetry: make_telem(offset + 1_000 + seq * 4_000, dom),
                }
            };
            let _ = trunk_txs[idx].send(ev);
            *produced.get_mut(&sysid).unwrap() += 1;
        };
        let send_truth =
            |produced: &mut BTreeMap<u8, u64>, idx: usize, seq: u64, nonfinite: bool| {
                let (sysid, dom, _, _) = domains[idx];
                let offset = u64::from(sysid) * 1_000_000;
                let mut state = VehicleState::at_origin_rest();
                state.pos_ned_m[0] = seq as f32 * 0.1;
                if nonfinite {
                    state.vel_ned_m_s[2] = f32::NAN;
                    state.actuators[0] = f32::INFINITY;
                }
                let _ = truth_txs[idx].send(SimTruthPoseTap {
                    companion_us: 500 + (seq + 1) * 20_000,
                    mcu_us: offset + (seq + 1) * 20_000,
                    mcu_offset_us: offset,
                    sysid,
                    domain: dom,
                    armed: true,
                    active_authority: ControlAuthority::CompanionTeleop,
                    state,
                    pose: Wgs84Pose {
                        lat_deg_e7: 302_672_000,
                        lon_deg_e7: -977_431_000,
                        alt_mm: 150_000,
                        relative_alt_mm: 0,
                        hdg_cdeg: 0,
                    },
                });
                *produced.get_mut(&sysid).unwrap() += 1;
            };

        if !stall_mcap {
            send_trunk(&mut produced, 0, 0);
            live_sink.wait_entered();
        }

        for step in 0..96u64 {
            for (idx, &(_, _, n_trunk, n_truth)) in domains.iter().enumerate() {
                if step < n_trunk {
                    let seq = if !stall_mcap && idx == 0 {
                        step + 1
                    } else {
                        step
                    };
                    send_trunk(&mut produced, idx, seq);
                }
                if step < n_truth {
                    send_truth(&mut produced, idx, step, step == 0);
                }
            }
            if step % 3 == 2 {
                std::thread::sleep(Duration::from_millis(2));
            }
        }

        drop(trunk_txs);
        drop(truth_txs);
        if !stall_mcap {
            live_sink.open();
        }

        let fg_summary = fg_thread.join().unwrap().unwrap();
        let (cursor, mcap_summary) = match (mcap_thread, deferred_mcap) {
            (Some(h), None) => h.join().unwrap().unwrap(),
            (None, Some((subs, rec))) => {
                spawn_sitl_mcap_recorder(subs, rec, |e| panic!("unexpected mcap error: {e}"))
                    .join()
                    .unwrap()
                    .unwrap()
            }
            _ => unreachable!(),
        };

        let rb = read_back_sitl(&cursor.into_inner());
        let live_state = live_sink.state.lock().unwrap();

        for (idx, &(sysid, _, _, _)) in domains.iter().enumerate() {
            let prod = produced[&sysid];
            let mcap_data: u64 = rb
                .by_topic
                .iter()
                .filter(|(t, _)| {
                    t.starts_with(&format!("/sysid/{sysid}/")) && !t.ends_with(TOPIC_DROPS)
                })
                .map(|(_, msgs)| u64::try_from(msgs.len()).unwrap())
                .sum();
            let mcap_drops: u64 = rb
                .by_topic
                .get(&format!("/sysid/{sysid}{TOPIC_DROPS}"))
                .map_or(0, |msgs| {
                    msgs.iter()
                        .map(|(_, _, v)| v["dropped"].as_u64().unwrap())
                        .sum()
                });
            let vm = mcap_summary.vehicles[idx];
            assert_eq!(vm.sysid, sysid);
            assert_eq!(vm.data_messages, mcap_data);
            assert_eq!(vm.dropped, mcap_drops);
            assert_eq!(vm.data_messages + vm.dropped, prod);

            let live_data = *live_state.data_by_sysid.get(&sysid).unwrap_or(&0);
            let live_drops = *live_state.drops_by_sysid.get(&sysid).unwrap_or(&0);
            let vf = fg_summary.vehicles[idx];
            assert_eq!(vf.sysid, sysid);
            assert_eq!(vf.data_messages, live_data);
            assert_eq!(vf.dropped, live_drops);
            assert_eq!(vf.data_messages + vf.dropped, prod);
        }

        if stall_mcap {
            assert!(mcap_summary.vehicles[0].dropped > mcap_summary.vehicles[1].dropped);
            assert!(mcap_summary.vehicles[1].dropped > mcap_summary.vehicles[2].dropped);
            assert!(mcap_summary.vehicles[2].dropped > 0);
            assert_eq!(fg_summary.total.dropped, 0);
            for (idx, &(sysid, _, _, _)) in domains.iter().enumerate() {
                assert_eq!(fg_summary.vehicles[idx].data_messages, produced[&sysid]);
            }
        } else {
            assert!(fg_summary.vehicles[0].dropped > fg_summary.vehicles[1].dropped);
            assert!(fg_summary.vehicles[1].dropped > fg_summary.vehicles[2].dropped);
            assert!(fg_summary.vehicles[2].dropped > 0);
            assert_eq!(mcap_summary.total.dropped, 0);
            for (idx, &(sysid, _, _, _)) in domains.iter().enumerate() {
                assert_eq!(mcap_summary.vehicles[idx].data_messages, produced[&sysid]);
            }
            // Verify non-finite truth floats serialized as null in the complete MCAP file.
            for sysid in [1u8, 2, 3] {
                let first_truth = &rb.by_topic[&format!("/sysid/{sysid}{TOPIC_TRUTH_POSE}")][0].2;
                assert!(first_truth["vel_ned_m_s"][2].is_null());
                assert!(first_truth["actuators"][0].is_null());
            }
        }
        // Check TOPIC_HEALTH was recorded too.
        assert!(rb.by_topic.contains_key(&format!("/sysid/1{TOPIC_HEALTH}")));
    }
}

/// Recording writer that tracks completed write calls and fails every write once `fail` is set
/// (simulating disk full mid-run, mirroring `telemetry_mcap::FailingFile`).
struct FailingFile {
    inner: Cursor<Vec<u8>>,
    fail: Arc<std::sync::atomic::AtomicBool>,
    writes: Arc<(Mutex<usize>, Condvar)>,
}

impl std::io::Write for FailingFile {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        if self.fail.load(std::sync::atomic::Ordering::SeqCst) {
            return Err(std::io::Error::other("disk full"));
        }
        let n = std::io::Write::write(&mut self.inner, buf)?;
        let (lock, cv) = &*self.writes;
        *lock.lock().unwrap() += 1;
        cv.notify_all();
        Ok(n)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl std::io::Seek for FailingFile {
    fn seek(&mut self, pos: std::io::SeekFrom) -> std::io::Result<u64> {
        self.inner.seek(pos)
    }
}

// spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
#[test]
fn multi_vehicle_mcap_write_failure_wakes_idle_vehicle_reports_mid_run_and_keeps_foxglove_live() {
    let (v1_trunk_tx, _) = broadcast::channel::<TrunkTapEvent>(4096);
    let (v1_truth_tx, _) = broadcast::channel::<SimTruthPoseTap>(4096);
    let (v2_trunk_tx, _) = broadcast::channel::<TrunkTapEvent>(4096);
    let (v2_truth_tx, _) = broadcast::channel::<SimTruthPoseTap>(4096);

    // Schedule idle vehicle 2 FIRST in `mcap_subs` (resolved by sysid to slot 1) so its trunk and
    // truth drain tasks poll Pending and park on `abort.notified()` before vehicle 1 flushes even
    // the first chunk, then fail chunk #2 while vehicle 2 stays open and idle.
    let mcap_subs = vec![
        VehicleTapSubscription {
            sysid: 2,
            trunk_boot_offset_us: 0,
            trunk_rx: v2_trunk_tx.subscribe(),
            truth_rx: v2_truth_tx.subscribe(),
        },
        VehicleTapSubscription {
            sysid: 1,
            trunk_boot_offset_us: 0,
            trunk_rx: v1_trunk_tx.subscribe(),
            truth_rx: v1_truth_tx.subscribe(),
        },
    ];
    let fg_subs = vec![
        VehicleTapSubscription {
            sysid: 1,
            trunk_boot_offset_us: 0,
            trunk_rx: v1_trunk_tx.subscribe(),
            truth_rx: v1_truth_tx.subscribe(),
        },
        VehicleTapSubscription {
            sysid: 2,
            trunk_boot_offset_us: 0,
            trunk_rx: v2_trunk_tx.subscribe(),
            truth_rx: v2_truth_tx.subscribe(),
        },
    ];

    let live_ctx = foxglove::Context::new();
    let live_sink = BlockingLiveSink::new(true);
    live_ctx.add_sink(live_sink.clone());
    let fg_thread = spawn_sitl_live_forwarder(&live_ctx, fg_subs).unwrap();

    let fail = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let writes = Arc::new((Mutex::new(0usize), Condvar::new()));
    let sink = FailingFile {
        inner: Cursor::new(Vec::new()),
        fail: Arc::clone(&fail),
        writes: Arc::clone(&writes),
    };
    let recorder = McapRecorder::new_sitl(sink, &[1, 2], 1_700_000_000_000, 0).unwrap();
    let header_writes = *writes.0.lock().unwrap();

    let (err_tx, err_rx) = std::sync::mpsc::channel();
    let mcap_thread = spawn_sitl_mcap_recorder(mcap_subs, recorder, move |err| {
        let _ = err_tx.send(err.to_string());
    });

    // Step 1: With fail == false and vehicle 2 completely idle, send one > 64 KiB chunk on
    // vehicle 1 and wait until FailingFile records that chunk flush. Because vehicle 2's tasks
    // were spawned first in LocalSet with empty receivers, both of vehicle 2's tasks are now
    // guaranteed to have polled Pending and parked on `abort.notified()`.
    let mut v1_sent = 0u64;
    for seq in 0..400u64 {
        let _ = v1_trunk_tx.send(TrunkTapEvent::Telemetry {
            rx_companion_us: 1_000 + seq * 4_000,
            clock_offset_us: Some(1_000_000),
            telemetry: make_telem(1_001_000 + seq * 4_000, VehicleDomain::Quadcopter),
        });
        v1_sent += 1;
    }
    {
        let (lock, cv) = &*writes;
        let count = lock.lock().unwrap();
        let (count, timeout) = cv
            .wait_timeout_while(count, Duration::from_secs(2), |c| *c <= header_writes)
            .unwrap();
        assert!(
            !timeout.timed_out() && *count > header_writes,
            "first chunk flush did not complete while priming MCAP thread"
        );
    }

    // Step 2: Arm the disk failure and force chunk #2 on vehicle 1 while vehicle 2 remains
    // parked on `abort.notified()` with open, idle senders.
    fail.store(true, std::sync::atomic::Ordering::SeqCst);
    for seq in 400..800u64 {
        let _ = v1_trunk_tx.send(TrunkTapEvent::Telemetry {
            rx_companion_us: 1_000 + seq * 4_000,
            clock_offset_us: Some(1_000_000),
            telemetry: make_telem(1_001_000 + seq * 4_000, VehicleDomain::Quadcopter),
        });
        v1_sent += 1;
    }

    // Callback and error result must arrive promptly BEFORE closing either vehicle's senders,
    // proving `trunk_abort.notify_waiters()` woke vehicle 2's parked trunk and truth tasks.
    let reported = err_rx
        .recv_timeout(Duration::from_secs(2))
        .expect("mid-run MCAP write failure callback did not fire while vehicle 2 stayed parked");
    assert!(reported.contains("I/O error"), "{reported}");

    let (join_tx, join_rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let _ = join_tx.send(mcap_thread.join().unwrap().is_err());
    });
    assert!(
        join_rx.recv_timeout(Duration::from_secs(2)).expect(
            "MCAP thread did not exit promptly after write error while senders stayed open"
        ),
        "MCAP thread must return Err on write failure"
    );

    // After MCAP has failed and exited, the independent Foxglove live sink must continue
    // receiving subsequent events from both vehicle 1 and vehicle 2 with zero drops.
    let mut v2_sent = 0u64;
    for seq in 800..810u64 {
        let _ = v1_trunk_tx.send(TrunkTapEvent::Telemetry {
            rx_companion_us: 1_000 + seq * 4_000,
            clock_offset_us: Some(1_000_000),
            telemetry: make_telem(1_001_000 + seq * 4_000, VehicleDomain::Quadcopter),
        });
        v1_sent += 1;
    }
    for seq in 0..8u64 {
        let _ = v2_trunk_tx.send(TrunkTapEvent::Telemetry {
            rx_companion_us: 2_000 + seq * 4_000,
            clock_offset_us: Some(2_000_000),
            telemetry: make_telem(2_002_000 + seq * 4_000, VehicleDomain::Rover),
        });
        v2_sent += 1;
        let _ = v2_truth_tx.send(SimTruthPoseTap {
            companion_us: 2_500 + (seq + 1) * 20_000,
            mcu_us: 2_000_000 + (seq + 1) * 20_000,
            mcu_offset_us: 2_000_000,
            sysid: 2,
            domain: VehicleDomain::Rover,
            armed: true,
            active_authority: ControlAuthority::CompanionTeleop,
            state: VehicleState::at_origin_rest(),
            pose: Wgs84Pose {
                lat_deg_e7: 302_672_000,
                lon_deg_e7: -977_431_000,
                alt_mm: 150_000,
                relative_alt_mm: 0,
                hdg_cdeg: 0,
            },
        });
        v2_sent += 1;
    }

    drop((v1_trunk_tx, v1_truth_tx, v2_trunk_tx, v2_truth_tx));
    let fg_summary = fg_thread.join().unwrap().unwrap();
    assert_eq!(fg_summary.total.dropped, 0);
    assert_eq!(fg_summary.vehicles[0].sysid, 1);
    assert_eq!(fg_summary.vehicles[0].data_messages, v1_sent);
    assert_eq!(fg_summary.vehicles[1].sysid, 2);
    assert_eq!(fg_summary.vehicles[1].data_messages, v2_sent);

    let live_state = live_sink.state.lock().unwrap();
    assert_eq!(live_state.data_by_sysid[&1], v1_sent);
    assert_eq!(live_state.data_by_sysid[&2], v2_sent);
    assert!(live_state.drops_by_sysid.is_empty());
}
