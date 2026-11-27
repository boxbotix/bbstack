// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `telemetry-mcap` integration oracle: a simulated MCU peer (the real `no_std`
//! `McuTrunkEndpoint`) drives the companion trunk over an in-memory duplex. The recording is read
//! back with the `mcap` crate's reader and every message is validated with the `jsonschema` crate
//! against the schema embedded in the file. Expected counts come from the peer's own tally, not
//! from the recorder.

use std::collections::BTreeMap;
use std::io::Cursor;
use std::time::Duration;

use bbnav::mcap_log::{
    McapRecorder, RecorderSummary, TOPIC_COMMAND, TOPIC_DROPS, TOPIC_HEALTH, TOPIC_TELEMETRY,
    run_mcap_recorder, start_foxglove_live,
};
use bbnav::{CompanionTrunkHandle, TrunkConfig, TrunkHealthSnapshot, spawn_companion_trunk_io};
use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, ImuTelemetry, MAX_WIRE_FRAME_LEN,
    McuTelemetry, McuTrunkEndpoint, VehicleDomain,
};
use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt, DuplexStream};
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::{Instant, MissedTickBehavior};
use tokio_tungstenite::tungstenite::{Message, client::IntoClientRequest};

const MCU_OFFSET_US: i64 = 420_000;
const TELEM_PERIOD: Duration = Duration::from_millis(4);

struct PeerPlan {
    domain: VehicleDomain,
    /// Telemetry ticks to emit (one frame per tick outside the blackout).
    ticks: u32,
    /// Ticks in this range send nothing and ignore companion traffic (cable pulled).
    blackout: std::ops::Range<u32>,
}

struct PeerReport {
    telemetry_sent: u64,
    commands_received: Vec<CompanionCommand>,
}

fn mcu_us(boot: Instant) -> u64 {
    let comp = i128::try_from(boot.elapsed().as_micros()).unwrap();
    u64::try_from(comp + i128::from(MCU_OFFSET_US)).unwrap()
}

fn telemetry(now_mcu_us: u64, domain: VehicleDomain) -> McuTelemetry {
    McuTelemetry {
        uptime_us: now_mcu_us,
        domain,
        active_authority: ControlAuthority::McuFailsafe,
        armed: false,
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        imu: ImuTelemetry::Sample {
            sample_mcu_us: now_mcu_us,
            latest_read_ok: true,
            body_rates_rad_s: [0.01, -0.02, 0.03],
            accel_body_m_s2: [0.0, 0.0, -9.806_65],
            temp_c: 30.0,
        },
        imu_fault_count: 0,
        loop_dt_us: 1_000,
        max_loop_dt_us: 1_100,
        failsafe_count: 0,
        crc_error_count: 0,
        schema_mismatch_count: 0,
    }
}

/// Simulated MCU: answers `Ping` with `Pong`, sends `Hello` when due and 250 Hz telemetry, and
/// keeps answering until `stop` after its telemetry ticks are spent.
fn spawn_peer(
    mcu_side: DuplexStream,
    plan: PeerPlan,
    mut stop: watch::Receiver<bool>,
) -> JoinHandle<PeerReport> {
    tokio::spawn(async move {
        let boot = Instant::now();
        let (mut rx, mut tx) = tokio::io::split(mcu_side);
        let mut ep = McuTrunkEndpoint::<8>::new();
        let mut ticker = tokio::time::interval(TELEM_PERIOD);
        ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);
        let mut rx_buf = [0u8; 256];
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tick = 0u32;
        let mut report = PeerReport {
            telemetry_sent: 0,
            commands_received: Vec::new(),
        };
        loop {
            let in_blackout = plan.blackout.contains(&tick);
            tokio::select! {
                biased;
                _ = stop.changed() => break,
                res = rx.read(&mut rx_buf) => {
                    let Ok(n) = res else { break };
                    if n == 0 { break; }
                    if in_blackout { continue; }
                    let step = ep.ingest_rx_bytes(mcu_us(boot), &rx_buf[..n]);
                    if let Some((_, cmd)) = step.latest_command {
                        report.commands_received.push(cmd);
                    }
                    while ep.has_pending_pong() {
                        let len = ep.encode_next_pong(mcu_us(boot), &mut wire).unwrap().unwrap().len();
                        tx.write_all(&wire[..len]).await.unwrap();
                    }
                }
                _ = ticker.tick(), if tick < plan.ticks => {
                    tick += 1;
                    if in_blackout { continue; }
                    let now = mcu_us(boot);
                    if ep.is_hello_due(now) {
                        let len = ep.encode_hello(now, &mut wire).unwrap().len();
                        tx.write_all(&wire[..len]).await.unwrap();
                    }
                    let len = ep.encode_telemetry(telemetry(now, plan.domain), &mut wire).unwrap().len();
                    tx.write_all(&wire[..len]).await.unwrap();
                    report.telemetry_sent += 1;
                }
            }
        }
        report
    })
}

/// Runs one trunk session against the peer, re-staging `HoldPosition` every 20 ms once the clock
/// locks (as a live producer does), until the peer's ticks are spent and every telemetry frame it
/// sent has been decoded.
async fn run_session(
    handle: CompanionTrunkHandle,
    peer: JoinHandle<PeerReport>,
    stop_peer: watch::Sender<bool>,
    plan_ticks: u32,
) -> (TrunkHealthSnapshot, PeerReport) {
    let total = Duration::from_millis(4 * u64::from(plan_ticks) + 100);
    let deadline = Instant::now() + total;
    while Instant::now() < deadline {
        if handle.latest_health().clock_locked {
            let _ = handle.set_command_mode(CompanionMode::HoldPosition);
        }
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    handle.clear_command_mode();
    tokio::time::sleep(Duration::from_millis(50)).await;
    let snapshot = handle.shutdown().await;
    let _ = stop_peer.send(true);
    let report = peer.await.unwrap();
    (snapshot, report)
}

fn spawn_trunk(tap_capacity: Option<usize>) -> (CompanionTrunkHandle, DuplexStream) {
    let (comp_side, mcu_side) = tokio::io::duplex(8192);
    let (comp_rx, comp_tx) = tokio::io::split(comp_side);
    let cfg = TrunkConfig {
        tap_capacity,
        ..TrunkConfig::default()
    };
    (
        spawn_companion_trunk_io(comp_rx, comp_tx, cfg).unwrap(),
        mcu_side,
    )
}

struct ReadBack {
    /// topic -> decoded messages `(log_time, publish_time, json)`.
    by_topic: BTreeMap<String, Vec<(u64, u64, serde_json::Value)>>,
    metadata: BTreeMap<String, BTreeMap<String, String>>,
}

/// Independent oracle: decode with the `mcap` reader and validate every message against the
/// `jsonschema` schema embedded in its own channel.
fn read_back(buf: &[u8]) -> ReadBack {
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
        let validator = validators.entry(msg.channel.id).or_insert_with(|| {
            let schema_json: serde_json::Value = serde_json::from_slice(&schema.data).unwrap();
            jsonschema::validator_for(&schema_json).unwrap()
        });
        let value: serde_json::Value = serde_json::from_slice(&msg.data).unwrap();
        if let Err(err) = validator.validate(&value) {
            panic!(
                "{} message fails its embedded schema: {err}",
                msg.channel.topic
            );
        }
        by_topic
            .entry(msg.channel.topic.clone())
            .or_default()
            .push((msg.log_time, msg.publish_time, value));
    }
    let metadata = mcap::read::LinearReader::new(buf)
        .unwrap()
        .filter_map(|r| match r.unwrap() {
            mcap::records::Record::Metadata(m) => Some((m.name, m.metadata)),
            _ => None,
        })
        .collect();
    ReadBack { by_topic, metadata }
}

fn count(rb: &ReadBack, topic: &str) -> usize {
    rb.by_topic.get(topic).map_or(0, Vec::len)
}

// spec: telemetry-mcap / Self-describing `.mcap` flight recorder channels
// spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
#[tokio::test(start_paused = true)]
async fn multi_domain_blackout_run_reads_back_from_embedded_schemas() {
    for (sysid, domain) in [
        (11u8, VehicleDomain::Quadcopter),
        (12, VehicleDomain::Rover),
        (13, VehicleDomain::SurfaceBoat),
    ] {
        let plan = PeerPlan {
            domain,
            ticks: 300,
            // 300 ms with no traffic: past the 200 ms stale timeout.
            blackout: 120..195,
        };
        let ticks = plan.ticks;
        let (handle, mcu_side) = spawn_trunk(Some(4096));
        let rx = handle.tap_receiver().unwrap();
        let recorder =
            McapRecorder::new(Cursor::new(Vec::new()), sysid, 1_700_000_000_000_000_000, 0)
                .unwrap();
        // A plain thread, not `spawn_blocking`: a running blocking task would stop the paused
        // test clock from auto-advancing.
        let recorder = std::thread::spawn(move || run_mcap_recorder(rx, recorder));
        let (stop_tx, stop_rx) = watch::channel(false);
        let peer = spawn_peer(mcu_side, plan, stop_rx);
        let (snapshot, report) = run_session(handle, peer, stop_tx, ticks).await;
        let (cursor, summary) = recorder.join().unwrap().unwrap();
        let rb = read_back(&cursor.into_inner());

        // 300 ticks minus the 75 blackout ticks.
        assert_eq!(report.telemetry_sent, 225, "{domain:?}");
        assert_eq!(snapshot.rx_telemetry_frames, 225, "{domain:?}");
        assert_eq!(summary.dropped, 0, "{domain:?}");
        assert_eq!(count(&rb, TOPIC_DROPS), 0, "{domain:?}");
        assert_eq!(count(&rb, TOPIC_TELEMETRY), 225, "{domain:?}");
        assert!(!report.commands_received.is_empty(), "{domain:?}");
        assert_eq!(
            u64::try_from(count(&rb, TOPIC_COMMAND)).unwrap(),
            snapshot.tx_commands_sent,
            "{domain:?}"
        );
        assert!(count(&rb, TOPIC_HEALTH) > 0, "{domain:?}");

        for (topic, msgs) in &rb.by_topic {
            assert!(
                msgs.windows(2).all(|w| w[0].0 <= w[1].0),
                "{domain:?} {topic}: log_time decreases"
            );
        }
        let telem = &rb.by_topic[TOPIC_TELEMETRY];
        assert!(
            telem
                .iter()
                .all(|(_, _, v)| v["domain"] == format!("{domain:?}"))
        );
        // publish_time = uptime_us - clock_offset_us when locked, else log_time.
        for (log, publish, v) in telem {
            let uptime_us = v["uptime_us"].as_u64().unwrap();
            match v["clock_offset_us"].as_i64() {
                Some(offset) => assert_eq!(
                    i128::from(*publish),
                    (i128::from(uptime_us) - i128::from(offset)) * 1_000
                ),
                None => assert_eq!(publish, log),
            }
        }
        assert!(
            telem.iter().any(|(_, _, v)| v["clock_offset_us"].is_i64()),
            "{domain:?}: clock never locked"
        );
        // The recorded offset is the peer's real clock offset (`MCU_OFFSET_US`); the duplex has
        // no wire delay, so ClockSync converges to within 1 ms of it, and a frame's publish_time
        // (when it was sampled) is at most 1 ms before its log_time (when it arrived).
        for (log, publish, v) in telem {
            if let Some(offset) = v["clock_offset_us"].as_i64() {
                assert!(
                    (offset - MCU_OFFSET_US).abs() <= 1_000,
                    "{domain:?}: offset {offset}"
                );
                assert!(
                    log.abs_diff(*publish) <= 1_000_000,
                    "{domain:?}: {log} vs {publish}"
                );
            }
        }
        // The blackout is visible: health goes Stale and comes back Healthy.
        let states: Vec<&str> = rb.by_topic[TOPIC_HEALTH]
            .iter()
            .map(|(_, _, v)| v["state"].as_str().unwrap())
            .collect();
        let stale_at = states
            .iter()
            .position(|s| *s == "Stale")
            .expect("blackout recorded");
        assert!(
            states[stale_at..].contains(&"Healthy"),
            "{domain:?}: no recovery"
        );

        let vehicle = &rb.metadata["vehicle"];
        assert_eq!(vehicle["sysid"], sysid.to_string());
        assert_eq!(vehicle["domain"], format!("{domain:?}"));
        assert_eq!(
            rb.metadata["clock"]["wall_clock_unix_ns"],
            "1700000000000000000"
        );
    }
}

// spec: telemetry-mcap / Non-blocking trunk telemetry tap with counted drop-oldest loss
#[tokio::test(start_paused = true)]
async fn stalled_recorder_changes_nothing_on_the_wire_and_counts_every_drop() {
    let plan = || PeerPlan {
        domain: VehicleDomain::Rover,
        ticks: 250,
        blackout: 0..0,
    };

    // Reference run: no tap.
    let (handle, mcu_side) = spawn_trunk(None);
    assert!(handle.tap_receiver().is_none());
    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(mcu_side, plan(), stop_rx);
    let (base_snap, base_report) = run_session(handle, peer, stop_tx, 250).await;

    // Same run with an 8-slot tap whose recorder never reads until the trunk has shut down, and
    // a second consumer that reads promptly to count what was published.
    let (handle, mcu_side) = spawn_trunk(Some(8));
    let stalled = handle.tap_receiver().unwrap();
    let mut prompt = handle.tap_receiver().unwrap();
    let tally = tokio::spawn(async move {
        let mut published = 0u64;
        loop {
            match prompt.recv().await {
                Ok(_) => published += 1,
                Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                    panic!("prompt consumer lagged by {n}")
                }
                Err(tokio::sync::broadcast::error::RecvError::Closed) => return published,
            }
        }
    });
    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(mcu_side, plan(), stop_rx);
    let (tap_snap, tap_report) = run_session(handle, peer, stop_tx, 250).await;
    let published = tally.await.unwrap();

    // The MCU sees the identical command stream and the companion the identical tick counts.
    assert_eq!(tap_report.commands_received, base_report.commands_received);
    assert!(!tap_report.commands_received.is_empty());
    assert_eq!(tap_snap.tx_pings_sent, base_snap.tx_pings_sent);
    assert_eq!(tap_snap.tx_commands_sent, base_snap.tx_commands_sent);
    assert_eq!(tap_snap.rx_telemetry_frames, base_snap.rx_telemetry_frames);

    let recorder = McapRecorder::new(Cursor::new(Vec::new()), 1, 0, 0).unwrap();
    let (cursor, summary) = std::thread::spawn(move || run_mcap_recorder(stalled, recorder))
        .join()
        .unwrap()
        .unwrap();
    let rb = read_back(&cursor.into_inner());
    // Only the newest 8 survive the stall; the rest are counted, not lost silently.
    let kept = u64::try_from(
        count(&rb, TOPIC_TELEMETRY) + count(&rb, TOPIC_COMMAND) + count(&rb, TOPIC_HEALTH),
    )
    .unwrap();
    assert_eq!(kept, 8);
    assert!(published > 8);
    assert_eq!(kept + summary.dropped, published);
    let drops = &rb.by_topic[TOPIC_DROPS];
    assert_eq!(drops.len(), 1);
    assert_eq!(drops[0].2["dropped"], published - 8);
    assert_eq!(
        summary,
        RecorderSummary {
            messages: 9,
            dropped: published - 8
        }
    );
}

// spec: telemetry-mcap / Read-only Foxglove WebSocket live telemetry server
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn foxglove_live_server_streams_telemetry_and_offers_no_client_control() {
    let (handle, mcu_side) = spawn_trunk(Some(4096));
    let live = start_foxglove_live(
        "127.0.0.1:0".parse().unwrap(),
        handle.tap_receiver().unwrap(),
    )
    .await
    .unwrap();
    let url = format!("ws://127.0.0.1:{}", live.port());
    let mut request = url.as_str().into_client_request().unwrap();
    request
        .headers_mut()
        .insert("sec-websocket-protocol", "foxglove.sdk.v1".parse().unwrap());
    let (mut ws, _) = tokio_tungstenite::connect_async(request.clone())
        .await
        .unwrap();
    // A second client subscribes and then never reads.
    let (mut slow, _) = tokio_tungstenite::connect_async(request).await.unwrap();

    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(
        mcu_side,
        PeerPlan {
            domain: VehicleDomain::SurfaceBoat,
            ticks: 250,
            blackout: 0..0,
        },
        stop_rx,
    );

    let mut telemetry_channel = None;
    let mut saw_server_info = false;
    let mut telemetry_payloads = 0;
    let mut subscribed = false;
    let started = Instant::now();
    while telemetry_payloads < 5 {
        assert!(
            started.elapsed() < Duration::from_secs(10),
            "no live telemetry"
        );
        let msg = tokio::time::timeout(Duration::from_secs(5), ws.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        match msg {
            Message::Text(text) => {
                let v: serde_json::Value = serde_json::from_str(&text).unwrap();
                match v["op"].as_str().unwrap() {
                    "serverInfo" => {
                        let caps: Vec<&str> = v["capabilities"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|c| c.as_str().unwrap())
                            .collect();
                        for forbidden in [
                            "clientPublish",
                            "parameters",
                            "parametersSubscribe",
                            "services",
                        ] {
                            assert!(!caps.contains(&forbidden), "server offers {forbidden}");
                        }
                        saw_server_info = true;
                    }
                    "advertise" => {
                        for ch in v["channels"].as_array().unwrap() {
                            assert_eq!(ch["encoding"], "json");
                            assert_eq!(ch["schemaEncoding"], "jsonschema");
                            if ch["topic"] == TOPIC_TELEMETRY {
                                telemetry_channel = ch["id"].as_u64();
                            }
                        }
                    }
                    _ => {}
                }
                if let (Some(id), false) = (telemetry_channel, subscribed) {
                    let sub = serde_json::json!({
                        "op": "subscribe",
                        "subscriptions": [{"id": 1, "channelId": id}],
                    })
                    .to_string();
                    ws.send(Message::text(sub.clone())).await.unwrap();
                    slow.send(Message::text(sub)).await.unwrap();
                    // A publish attempt the server must not act on.
                    ws.send(Message::text(
                        serde_json::json!({
                            "op": "advertise",
                            "channels": [{"id": 1, "topic": "/cmd", "encoding": "json", "schemaName": "x"}],
                        })
                        .to_string(),
                    ))
                    .await
                    .unwrap();
                    subscribed = true;
                }
            }
            Message::Binary(bin) => {
                // opcode 0x01 messageData: u32 subscription id, u64 timestamp, payload.
                if bin.first() == Some(&0x01) {
                    let v: serde_json::Value = serde_json::from_slice(&bin[13..]).unwrap();
                    assert_eq!(v["domain"], "SurfaceBoat");
                    assert!(v["uptime_us"].is_u64());
                    telemetry_payloads += 1;
                }
            }
            _ => {}
        }
    }
    assert!(saw_server_info);

    let snapshot = handle.shutdown().await;
    let _ = stop_tx.send(true);
    let report = peer.await.unwrap();
    let summary = live.stop().await;
    // Nothing staged a command; a client cannot cause one.
    assert_eq!(snapshot.tx_commands_sent, 0);
    assert!(report.commands_received.is_empty());
    assert!(summary.messages > 0);
    drop(slow);
}
