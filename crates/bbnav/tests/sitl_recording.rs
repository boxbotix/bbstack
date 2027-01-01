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

    // Connect a real Foxglove WebSocket client and verify read-only serverInfo + all 27 advertised
    // `/sysid/<n>/...` channels with `jsonschema` schemas (8 trunk channels + `/sim/truth_pose`).
    let mut ws = foxglove_client(fg_port).await;
    let mut saw_server_info = false;
    let mut advertised_channels: BTreeMap<String, (u64, serde_json::Value)> = BTreeMap::new();
    let deadline = tokio::time::Instant::now() + WAIT;
    while (!saw_server_info || advertised_channels.len() < 27)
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
        27,
        "expected 3 * 9 advertised channels"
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
    assert_eq!(rb.schema_count, 9, "9 shared schemas across all 3 vehicles");
    assert_eq!(rb.channel_count, 27, "3 * 9 channels");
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
    total_data: u64,
    total_drops: u64,
    data_by_sysid: BTreeMap<u8, u64>,
    drops_by_sysid: BTreeMap<u8, u64>,
}

/// Ensures a closed [`BlockingLiveSink`] is reopened on unwind so `fg_thread` never strands.
struct LiveSinkOpenGuard {
    sink: Arc<BlockingLiveSink>,
}

impl Drop for LiveSinkOpenGuard {
    fn drop(&mut self) {
        self.sink.open();
    }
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

    fn wait_entered(&self, timeout: Duration) -> Result<(), String> {
        let s = self.state.lock().unwrap();
        let (s, _) = self
            .cv
            .wait_timeout_while(s, timeout, |s| !s.entered)
            .unwrap();
        if s.entered {
            Ok(())
        } else {
            Err("timed out waiting for BlockingLiveSink::log entry".to_string())
        }
    }

    fn total_data(&self) -> u64 {
        self.state.lock().unwrap().total_data
    }

    fn wait_drained_to(&self, target_data: u64, timeout: Duration) -> Result<u64, String> {
        let s = self.state.lock().unwrap();
        let (s, _) = self
            .cv
            .wait_timeout_while(s, timeout, |s| {
                s.total_data < target_data && s.total_drops == 0
            })
            .unwrap();
        if s.total_drops > 0 {
            return Err(format!(
                "unstalled Foxglove live sink reported {} dropped messages while syncing to {target_data} (drained {})",
                s.total_drops, s.total_data
            ));
        }
        if s.total_data < target_data {
            return Err(format!(
                "timed out waiting for Foxglove live sink to drain {target_data} messages (drained {})",
                s.total_data
            ));
        }
        Ok(s.total_data)
    }

    fn open(&self) {
        let mut s = self
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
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
        if topic.ends_with(TOPIC_DROPS) {
            let v: serde_json::Value = serde_json::from_slice(msg).unwrap();
            let dropped = v["dropped"].as_u64().unwrap();
            *s.drops_by_sysid.entry(sysid).or_default() += dropped;
            s.total_drops += dropped;
        } else {
            *s.data_by_sysid.entry(sysid).or_default() += 1;
            s.total_data += 1;
        }
        self.cv.notify_all();
        while !s.open {
            s = self.cv.wait(s).unwrap();
        }
        Ok(())
    }
}

const MCAP_MAGIC_LEN: usize = 8;
const MCAP_OP_CHUNK: u8 = 0x06;
const MCAP_OP_MESSAGE_INDEX: u8 = 0x07;

#[derive(Default)]
struct McapFlushState {
    flushed_messages: u64,
    flushed_chunks: u64,
}

/// Shared condvar progress handle updated by [`ObservingMcapWriter`] whenever `mcap::Writer`
/// finishes a chunk and emits its uncompressed `MessageIndex` records.
struct McapFlushProgress {
    state: Mutex<McapFlushState>,
    cv: Condvar,
}

impl McapFlushProgress {
    fn flushed_messages(&self) -> u64 {
        self.state.lock().unwrap().flushed_messages
    }

    fn flushed_chunks(&self) -> u64 {
        self.state.lock().unwrap().flushed_chunks
    }

    fn wait_flushed_messages(
        &self,
        min_messages: u64,
        timeout: Duration,
    ) -> Result<(u64, u64), String> {
        let s = self.state.lock().unwrap();
        let (s, _) = self
            .cv
            .wait_timeout_while(s, timeout, |s| {
                s.flushed_chunks == 0 || s.flushed_messages < min_messages
            })
            .unwrap();
        if s.flushed_chunks == 0 || s.flushed_messages < min_messages {
            return Err(format!(
                "timed out waiting for MCAP writer to flush >= 1 chunk and >= {min_messages} messages (flushed {} messages across {} chunks)",
                s.flushed_messages, s.flushed_chunks
            ));
        }
        Ok((s.flushed_chunks, s.flushed_messages))
    }

    fn wait_in_flight_below(
        &self,
        total_produced: u64,
        max_in_flight: u64,
        timeout: Duration,
    ) -> Result<u64, String> {
        let s = self.state.lock().unwrap();
        let (s, _) = self
            .cv
            .wait_timeout_while(s, timeout, |s| {
                total_produced.saturating_sub(s.flushed_messages) >= max_in_flight
            })
            .unwrap();
        if total_produced.saturating_sub(s.flushed_messages) >= max_in_flight {
            return Err(format!(
                "timed out waiting for MCAP writer to flush below {max_in_flight} in-flight messages (produced {total_produced}, flushed {} across {} chunks)",
                s.flushed_messages, s.flushed_chunks
            ));
        }
        Ok(s.flushed_messages)
    }
}

/// In-memory `Write + Seek` sink that incrementally scans completed top-level MCAP `Chunk`
/// (`0x06`) and `MessageIndex` (`0x07`) records to track exact flushed message counts without
/// buffering overhead or timed sleeps.
struct ObservingMcapWriter {
    inner: Cursor<Vec<u8>>,
    scan_pos: usize,
    progress: Arc<McapFlushProgress>,
}

impl ObservingMcapWriter {
    fn new() -> (Self, Arc<McapFlushProgress>) {
        let progress = Arc::new(McapFlushProgress {
            state: Mutex::new(McapFlushState::default()),
            cv: Condvar::new(),
        });
        (
            Self {
                inner: Cursor::new(Vec::new()),
                scan_pos: 0,
                progress: Arc::clone(&progress),
            },
            progress,
        )
    }

    fn into_inner(self) -> Vec<u8> {
        self.inner.into_inner()
    }

    fn scan_completed_records(&mut self) {
        let cursor_pos = usize::try_from(self.inner.position()).unwrap_or(usize::MAX);
        let buf = self.inner.get_ref();
        if buf.len() < MCAP_MAGIC_LEN {
            return;
        }
        if self.scan_pos == 0 {
            self.scan_pos = MCAP_MAGIC_LEN;
        }

        let mut messages_delta = 0u64;
        let mut chunks_delta = 0u64;
        while self.scan_pos + 9 <= buf.len() {
            let op = buf[self.scan_pos];
            let len = u64::from_le_bytes(
                buf[self.scan_pos + 1..self.scan_pos + 9]
                    .try_into()
                    .unwrap(),
            );
            if len == u64::MAX {
                // Open chunk placeholder length; wait until `ChunkWriter::finish` patches it.
                break;
            }
            let Ok(len_usize) = usize::try_from(len) else {
                break;
            };
            let Some(end) = self
                .scan_pos
                .checked_add(9)
                .and_then(|p| p.checked_add(len_usize))
            else {
                break;
            };
            if end > buf.len() {
                break;
            }
            if op == MCAP_OP_CHUNK && cursor_pos < end {
                // Cursor is still rewound patching the chunk header before seeking back to End(0).
                break;
            }
            if op == MCAP_OP_CHUNK {
                chunks_delta += 1;
            } else if op == MCAP_OP_MESSAGE_INDEX {
                assert!(len_usize >= 6, "malformed MCAP MessageIndex record");
                let body = &buf[self.scan_pos + 9..end];
                let records_byte_len = u32::from_le_bytes(body[2..6].try_into().unwrap()) as usize;
                assert_eq!(
                    records_byte_len + 6,
                    len_usize,
                    "MCAP MessageIndex length mismatch"
                );
                assert_eq!(
                    records_byte_len % 16,
                    0,
                    "MCAP MessageIndex entry alignment mismatch"
                );
                messages_delta += (records_byte_len / 16) as u64;
            }
            self.scan_pos = end;
        }

        if messages_delta > 0 || chunks_delta > 0 {
            let mut s = self.progress.state.lock().unwrap();
            s.flushed_messages += messages_delta;
            s.flushed_chunks += chunks_delta;
            self.progress.cv.notify_all();
        }
    }
}

impl std::io::Write for ObservingMcapWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let n = self.inner.write(buf)?;
        self.scan_completed_records();
        Ok(n)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.inner.flush()
    }
}

impl std::io::Seek for ObservingMcapWriter {
    fn seek(&mut self, pos: std::io::SeekFrom) -> std::io::Result<u64> {
        let pos = self.inner.seek(pos)?;
        self.scan_completed_records();
        Ok(pos)
    }
}

fn make_telem(uptime_us: u64, domain: VehicleDomain) -> McuTelemetry {
    McuTelemetry {
        uptime_us,
        domain: Some(domain),
        param_status: ParamLoadStatus::Loaded,
        active_authority: ControlAuthority::CompanionTeleop,
        armed: true,
        arm_blockers: 0,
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
fn drain_sync_helpers_track_live_data_mcap_chunks_and_bound_waits() {
    // 1. BlockingLiveSink bounds wait_entered and wait_drained_to and fails early on drop reports.
    let ctx = foxglove::Context::new();
    let sink = BlockingLiveSink::new(true);
    ctx.add_sink(sink.clone());

    assert!(sink.wait_entered(Duration::from_millis(15)).is_err());

    let ch_telem = ctx
        .channel_builder("/sysid/1/mcu/telemetry")
        .message_encoding("json")
        .build_raw()
        .unwrap();
    let ch_drops = ctx
        .channel_builder("/sysid/1/bbnav/recorder_drops")
        .message_encoding("json")
        .build_raw()
        .unwrap();

    ch_telem.log(b"{}");
    ch_telem.log(b"{}");
    assert!(sink.wait_entered(Duration::from_millis(50)).is_ok());
    assert_eq!(sink.wait_drained_to(2, Duration::from_millis(50)), Ok(2));
    assert!(sink.wait_drained_to(3, Duration::from_millis(15)).is_err());

    ch_drops.log(br#"{"consumer":"foxglove","dropped":4,"dropped_total":4}"#);
    let drop_err = sink
        .wait_drained_to(3, Duration::from_millis(50))
        .expect_err("drop report must fail unstalled drain wait");
    assert!(drop_err.contains("4 dropped"), "{drop_err}");

    // 2. ObservingMcapWriter tracks exact flushed MessageIndex counts across > 64 KiB chunks and
    //    bounds waits with timeout before a chunk flushes.
    let (writer, progress) = ObservingMcapWriter::new();
    let mut rec = McapRecorder::new_sitl(writer, &[1], 1_700_000_000_000, 0).unwrap();
    assert_eq!(progress.flushed_messages(), 0);
    assert_eq!(progress.flushed_chunks(), 0);
    assert!(
        progress
            .wait_flushed_messages(1, Duration::from_millis(15))
            .is_err()
    );
    assert!(
        progress
            .wait_in_flight_below(192, 192, Duration::from_millis(15))
            .is_err()
    );

    for seq in 0..200u64 {
        rec.record_for(
            0,
            0,
            &TrunkTapEvent::Telemetry {
                rx_companion_us: 1_000 + seq * 4_000,
                clock_offset_us: Some(1_000_000),
                telemetry: make_telem(1_001_000 + seq * 4_000, VehicleDomain::Quadcopter),
            },
        )
        .unwrap();
    }
    let (flushed_chunks, flushed_messages) = progress
        .wait_flushed_messages(1, Duration::from_millis(50))
        .expect("200 telemetry records (> 64 KiB) must flush at least one chunk before finish");
    assert_eq!(flushed_chunks, progress.flushed_chunks());
    assert_eq!(flushed_messages, progress.flushed_messages());
    assert!(flushed_chunks >= 1);
    assert!(
        flushed_messages > 0 && flushed_messages < 200,
        "expected partial mid-stream flush count in (0, 200), got {flushed_messages}"
    );
    assert!(
        progress
            .wait_flushed_messages(flushed_messages + 1, Duration::from_millis(15))
            .is_err()
    );
    assert!(
        progress
            .wait_in_flight_below(200, 192, Duration::from_millis(50))
            .is_ok()
    );

    let finish_handle = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(15));
        rec.finish_detailed().unwrap()
    });
    let (final_chunks, final_messages) = progress
        .wait_flushed_messages(200, WAIT)
        .expect("wait_flushed_messages must block until background finish flushes all 200 records");
    let (_writer, summary) = finish_handle.join().unwrap();
    assert_eq!(summary.vehicles[0].data_messages, 200);
    assert_eq!(final_messages, 200);
    assert_eq!(progress.flushed_messages(), 200);
    assert!(final_chunks >= 2);
    assert_eq!(final_chunks, progress.flushed_chunks());
}

// spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
#[test]
fn three_interleaved_vehicles_unequal_losses_with_independent_mcap_and_foxglove_stalls() {
    // For `stall_mcap == true`, Foxglove logs every message directly into `BlockingLiveSink`, so
    // keeping total in-flight messages below `LIVE_MAX_IN_FLIGHT` (< 16) prevents overflow on all
    // six 16-slot broadcasts regardless of OS scheduling.
    const LIVE_CHANNEL_CAP: usize = 16;
    const LIVE_MAX_IN_FLIGHT: u64 = 8;

    // For `stall_mcap == false`, `McapRecorder::new_sitl` chunks every `RECORDER_CHUNK_BYTES`
    // (64 KiB, ~125-150 JSON messages) before emitting `Chunk` + `MessageIndex` records to `W`.
    // Bounding total in-flight messages across all six channels below `MCAP_MAX_IN_FLIGHT` (192,
    // which always exceeds 64 KiB so a chunk flush is guaranteed once drained) guarantees every
    // individual 256-slot channel holds <= 197 < 256 unread items under any scheduling order,
    // while the blocked Foxglove sink overflows all six channels by unequal positive counts.
    const MCAP_CHANNEL_CAP: usize = 256;
    const MCAP_MAX_IN_FLIGHT: u64 = 192;

    for stall_mcap in [true, false] {
        let (channel_cap, domains) = if stall_mcap {
            (
                LIVE_CHANNEL_CAP,
                [
                    (1u8, VehicleDomain::Quadcopter, 96u64, 48u64),
                    (2u8, VehicleDomain::Rover, 56u64, 32u64),
                    (3u8, VehicleDomain::SurfaceBoat, 28u64, 20u64),
                ],
            )
        } else {
            (
                MCAP_CHANNEL_CAP,
                [
                    (1u8, VehicleDomain::Quadcopter, 384u64, 320u64),
                    (2u8, VehicleDomain::Rover, 336u64, 288u64),
                    (3u8, VehicleDomain::SurfaceBoat, 288u64, 272u64),
                ],
            )
        };

        let mut trunk_txs = Vec::new();
        let mut truth_txs = Vec::new();
        let mut mcap_subs = Vec::new();
        let mut fg_subs = Vec::new();
        let mut produced = BTreeMap::new();

        for &(sysid, _, _, _) in &domains {
            let (ttx, _) = broadcast::channel::<TrunkTapEvent>(channel_cap);
            let (ptx, _) = broadcast::channel::<SimTruthPoseTap>(channel_cap);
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
        let _open_guard = LiveSinkOpenGuard {
            sink: Arc::clone(&live_sink),
        };
        live_ctx.add_sink(live_sink.clone());
        let fg_thread = spawn_sitl_live_forwarder(&live_ctx, fg_subs).unwrap();

        let (mcap_writer, mcap_progress) = ObservingMcapWriter::new();
        let recorder =
            McapRecorder::new_sitl(mcap_writer, &[1, 2, 3], 1_700_000_000_000, 0).unwrap();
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
        let mut total_produced = 0u64;
        let send_trunk =
            |produced: &mut BTreeMap<u8, u64>, total: &mut u64, idx: usize, seq: u64| {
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
                *total += 1;
            };
        let send_truth = |produced: &mut BTreeMap<u8, u64>,
                          total: &mut u64,
                          idx: usize,
                          seq: u64,
                          nonfinite: bool| {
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
            *total += 1;
        };

        if !stall_mcap {
            send_trunk(&mut produced, &mut total_produced, 0, 0);
            live_sink
                .wait_entered(WAIT)
                .expect("stalled Foxglove live sink did not block on first event");
        }

        let max_steps = domains.iter().map(|&(_, _, t, p)| t.max(p)).max().unwrap();
        for step in 0..max_steps {
            for (idx, &(_, _, n_trunk, n_truth)) in domains.iter().enumerate() {
                if step < n_trunk {
                    let seq = if !stall_mcap && idx == 0 {
                        step + 1
                    } else {
                        step
                    };
                    send_trunk(&mut produced, &mut total_produced, idx, seq);
                }
                if step < n_truth {
                    send_truth(&mut produced, &mut total_produced, idx, step, step == 0);
                }
            }
            if stall_mcap {
                if total_produced.saturating_sub(live_sink.total_data()) >= LIVE_MAX_IN_FLIGHT {
                    live_sink
                        .wait_drained_to(total_produced, WAIT)
                        .expect("unstalled Foxglove live sink failed to drain");
                }
            } else if total_produced.saturating_sub(mcap_progress.flushed_messages())
                >= MCAP_MAX_IN_FLIGHT
            {
                mcap_progress
                    .wait_in_flight_below(total_produced, MCAP_MAX_IN_FLIGHT, WAIT)
                    .expect("unstalled MCAP writer failed to flush chunk");
            }
        }

        drop(trunk_txs);
        drop(truth_txs);
        if !stall_mcap {
            live_sink.open();
        }

        let fg_summary = fg_thread.join().unwrap().unwrap();
        let (writer, mcap_summary) = match (mcap_thread, deferred_mcap) {
            (Some(h), None) => h.join().unwrap().unwrap(),
            (None, Some((subs, rec))) => {
                spawn_sitl_mcap_recorder(subs, rec, |e| panic!("unexpected mcap error: {e}"))
                    .join()
                    .unwrap()
                    .unwrap()
            }
            _ => unreachable!(),
        };

        let rb = read_back_sitl(&writer.into_inner());
        let (live_data_by_sysid, live_drops_by_sysid) = {
            let live_state = live_sink.state.lock().unwrap();
            (
                live_state.data_by_sysid.clone(),
                live_state.drops_by_sysid.clone(),
            )
        };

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

            let live_data = *live_data_by_sysid.get(&sysid).unwrap_or(&0);
            let live_drops = *live_drops_by_sysid.get(&sysid).unwrap_or(&0);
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
            assert_eq!(mcap_progress.flushed_messages(), total_produced);
            assert!(
                mcap_progress.flushed_chunks() >= 10,
                "expected >= 10 flushed MCAP chunks across synchronization checkpoints, got {}",
                mcap_progress.flushed_chunks()
            );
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

const DISK_FULL_MSG: &str = "disk full";

/// Extracts the underlying I/O error message from an [`mcap::McapError`] across both
/// `McapError::Io(err)` (`Write::write_all` / zstd flush paths) and
/// `McapError::Parse(binrw::Error::Io(err))` (`binrw::BinWrite::write_le` chunk-header paths).
fn mcap_write_io_cause(err: &mcap::McapError) -> Option<String> {
    match err {
        mcap::McapError::Io(io_err) => Some(io_err.to_string()),
        mcap::McapError::Parse(parse_err) => {
            // `binrw` is not a direct dependency of `bbnav`; `binrw::Error::Io` formats directly
            // as the wrapped `io::Error`'s Display string, whereas every non-I/O `binrw::Error`
            // variant includes `" at 0x"` or `"no variants matched"`.
            let root = parse_err.root_cause().to_string();
            if root.contains(" at 0x") || root.starts_with("no variants matched") {
                None
            } else {
                Some(root)
            }
        }
        _ => None,
    }
}

/// Recording writer built on [`ObservingMcapWriter`] that accepts writes until `fail` is armed,
/// then fails every subsequent write with `DISK_FULL_MSG` (simulating disk full mid-run).
struct FailingFile {
    inner: ObservingMcapWriter,
    fail: Arc<std::sync::atomic::AtomicBool>,
    failed_writes: Arc<std::sync::atomic::AtomicUsize>,
}

impl std::io::Write for FailingFile {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        if self.fail.load(std::sync::atomic::Ordering::SeqCst) {
            self.failed_writes
                .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            return Err(std::io::Error::other(DISK_FULL_MSG));
        }
        self.inner.write(buf)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.inner.flush()
    }
}

impl std::io::Seek for FailingFile {
    fn seek(&mut self, pos: std::io::SeekFrom) -> std::io::Result<u64> {
        self.inner.seek(pos)
    }
}

/// Writer that counts `write()` calls and injects `DISK_FULL_MSG` once `fail_at_write` is reached.
struct IndexedFailingWriter {
    inner: Cursor<Vec<u8>>,
    writes: Arc<std::sync::atomic::AtomicUsize>,
    fail_at_write: Option<usize>,
}

impl std::io::Write for IndexedFailingWriter {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let idx = self
            .writes
            .fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        if self.fail_at_write == Some(idx) {
            return Err(std::io::Error::other(DISK_FULL_MSG));
        }
        self.inner.write(buf)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.inner.flush()
    }
}

impl std::io::Seek for IndexedFailingWriter {
    fn seek(&mut self, pos: std::io::SeekFrom) -> std::io::Result<u64> {
        self.inner.seek(pos)
    }
}

// spec: telemetry-mcap / Self-describing `/sim/truth_pose` ground-truth channel and multi-vehicle SITL per-sink recording
#[test]
fn mcap_write_failure_at_every_write_offset_reports_injected_io_cause() {
    // 1. Non-I/O errors (including a real binrw UTF-8 parse error) and unrelated I/O messages
    //    must not masquerade as the injected `DISK_FULL_MSG` write failure.
    assert_eq!(mcap_write_io_cause(&mcap::McapError::BadMagic), None);
    assert_eq!(
        mcap_write_io_cause(&mcap::McapError::AttemptedWriteAfterFailure),
        None
    );
    let non_io_parse = mcap::parse_record(0x01, &[0x02, 0x00, 0x00, 0x00, 0xff, 0xfe])
        .expect_err("invalid UTF-8 Header record must fail with McapError::Parse");
    assert!(
        matches!(non_io_parse, mcap::McapError::Parse(_)),
        "expected McapError::Parse, got {non_io_parse:?}"
    );
    assert_eq!(mcap_write_io_cause(&non_io_parse), None);
    assert_eq!(
        mcap_write_io_cause(&mcap::McapError::Io(std::io::Error::other(
            "other io error"
        )))
        .as_deref(),
        Some("other io error")
    );

    // 2. Baseline: measure exact write() calls across header setup and 200 telemetry messages
    //    (> 64 KiB, exercising chunk #1 placeholder header, zstd flush, chunk #1 header patch,
    //    MessageIndex, and chunk #2 placeholder header).
    let baseline_writes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let mut baseline = McapRecorder::new_sitl(
        IndexedFailingWriter {
            inner: Cursor::new(Vec::new()),
            writes: Arc::clone(&baseline_writes),
            fail_at_write: None,
        },
        &[1, 2],
        1_700_000_000_000,
        0,
    )
    .expect("baseline recorder init");
    let header_writes = baseline_writes.load(std::sync::atomic::Ordering::SeqCst);
    for seq in 0..200u64 {
        baseline
            .record_for(
                0,
                0,
                &TrunkTapEvent::Telemetry {
                    rx_companion_us: 1_000 + seq * 4_000,
                    clock_offset_us: Some(1_000_000),
                    telemetry: make_telem(1_001_000 + seq * 4_000, VehicleDomain::Quadcopter),
                },
            )
            .unwrap();
    }
    let post_record_writes = baseline_writes.load(std::sync::atomic::Ordering::SeqCst);
    assert!(
        post_record_writes > header_writes + 5,
        "expected multiple post-header writes across chunk open/flush/index, got {header_writes}..{post_record_writes}"
    );

    // 3. Inject DISK_FULL_MSG at every post-header write() offset exercised by the 200-message
    //    stream and verify every error carries the exact injected I/O cause across both
    //    `McapError::Io` and `McapError::Parse(binrw::Error::Io)` ("Record parse failed") paths.
    let mut io_hits = 0usize;
    let mut parse_io_hits = 0usize;
    for fail_idx in header_writes..post_record_writes {
        let mut rec = McapRecorder::new_sitl(
            IndexedFailingWriter {
                inner: Cursor::new(Vec::new()),
                writes: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
                fail_at_write: Some(fail_idx),
            },
            &[1, 2],
            1_700_000_000_000,
            0,
        )
        .expect("post-header fail_idx must not fail recorder init");

        let mut observed_err = None;
        for seq in 0..200u64 {
            if let Err(err) = rec.record_for(
                0,
                0,
                &TrunkTapEvent::Telemetry {
                    rx_companion_us: 1_000 + seq * 4_000,
                    clock_offset_us: Some(1_000_000),
                    telemetry: make_telem(1_001_000 + seq * 4_000, VehicleDomain::Quadcopter),
                },
            ) {
                observed_err = Some(err);
                break;
            }
        }
        let err = observed_err.unwrap_or_else(|| {
            panic!("expected write failure at post-header offset {fail_idx} within 200 messages")
        });
        match &err {
            mcap::McapError::Io(_) => io_hits += 1,
            mcap::McapError::Parse(_) => {
                assert_eq!(err.to_string(), "Record parse failed");
                parse_io_hits += 1;
            }
            other => panic!("unexpected McapError variant at write {fail_idx}: {other:?}"),
        }
        assert_eq!(
            mcap_write_io_cause(&err).as_deref(),
            Some(DISK_FULL_MSG),
            "write failure at offset {fail_idx} lost injected I/O cause: {err:?}"
        );
    }
    assert!(io_hits > 0, "expected >= 1 McapError::Io hit");
    assert!(
        parse_io_hits > 0,
        "expected >= 1 McapError::Parse(binrw::Error::Io) hit during binrw chunk header writes"
    );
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

    let (inner, progress) = ObservingMcapWriter::new();
    let fail = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let failed_writes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let sink = FailingFile {
        inner,
        fail: Arc::clone(&fail),
        failed_writes: Arc::clone(&failed_writes),
    };
    let recorder = McapRecorder::new_sitl(sink, &[1, 2], 1_700_000_000_000, 0).unwrap();

    let (err_tx, err_rx) = std::sync::mpsc::channel();
    let mcap_thread = spawn_sitl_mcap_recorder(mcap_subs, recorder, move |err| {
        let _ = err_tx.send((err.to_string(), mcap_write_io_cause(err)));
    });

    // Step 1: With fail == false and vehicle 2 completely idle, send > 64 KiB on vehicle 1 and
    // wait until `ObservingMcapWriter` observes a complete flushed chunk and its `MessageIndex`.
    // Because vehicle 2's tasks were spawned first in LocalSet with empty receivers, both of
    // vehicle 2's tasks are now guaranteed to have polled Pending and parked on
    // `abort.notified()`.
    let mut v1_sent = 0u64;
    for seq in 0..400u64 {
        let _ = v1_trunk_tx.send(TrunkTapEvent::Telemetry {
            rx_companion_us: 1_000 + seq * 4_000,
            clock_offset_us: Some(1_000_000),
            telemetry: make_telem(1_001_000 + seq * 4_000, VehicleDomain::Quadcopter),
        });
        v1_sent += 1;
    }
    let (flushed_chunks, flushed_messages) = progress
        .wait_flushed_messages(1, WAIT)
        .expect("first chunk flush did not complete while priming MCAP thread");
    assert!(flushed_chunks >= 1 && flushed_messages > 0);

    // Step 2: Arm the disk failure and force another chunk flush on vehicle 1 while vehicle 2
    // remains parked on `abort.notified()` with open, idle senders.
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
    let (reported_display, reported_io_cause) = err_rx
        .recv_timeout(WAIT)
        .expect("mid-run MCAP write failure callback did not fire while vehicle 2 stayed parked");
    assert_eq!(
        reported_io_cause.as_deref(),
        Some(DISK_FULL_MSG),
        "expected injected disk-full I/O cause in callback, got display={reported_display:?}"
    );
    assert!(
        failed_writes.load(std::sync::atomic::Ordering::SeqCst) >= 1,
        "FailingFile must have injected at least one write failure"
    );

    let (join_tx, join_rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let outcome = mcap_thread
            .join()
            .unwrap()
            .err()
            .map(|err| (err.to_string(), mcap_write_io_cause(&err)));
        let _ = join_tx.send(outcome);
    });
    let (join_display, join_io_cause) = join_rx
        .recv_timeout(WAIT)
        .expect("MCAP thread did not exit promptly after write error while senders stayed open")
        .expect("MCAP thread must return Err on write failure");
    assert_eq!(
        join_io_cause.as_deref(),
        Some(DISK_FULL_MSG),
        "expected injected disk-full I/O cause from MCAP thread exit, got display={join_display:?}"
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
