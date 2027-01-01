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
    run_mcap_recorder, spawn_live_forwarder, spawn_mcap_recorder, start_foxglove_live,
};
use bbnav::{CompanionTrunkHandle, TrunkConfig, TrunkHealthSnapshot, spawn_companion_trunk_io};
use bbwire::{
    CompanionCommand, CompanionMode, ControlAuthority, HelloFrame, ImuTelemetry,
    MAX_WIRE_FRAME_LEN, McuFrame, McuTelemetry, McuTrunkEndpoint, VehicleDomain,
    WIRE_PROTOCOL_VERSION, WIRE_SCHEMA_HASH, encode_mcu_frame,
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
    /// When each companion `Ping` and accepted `CompanionCommand` arrived at the MCU.
    ping_arrivals: Vec<Instant>,
    command_arrivals: Vec<Instant>,
}

/// Telemetry tick whose frame carries a NaN quaternion element and an infinite body rate, as a
/// faulty MCU estimator could send; the wire accepts it, so the recording must too.
const NONFINITE_TICK: u32 = 10;

/// Largest gap between consecutive arrivals.
fn max_gap(arrivals: &[Instant]) -> Duration {
    arrivals
        .windows(2)
        .map(|w| w[1] - w[0])
        .max()
        .unwrap_or_default()
}

fn mcu_us(boot: Instant) -> u64 {
    let comp = i128::try_from(boot.elapsed().as_micros()).unwrap();
    u64::try_from(comp + i128::from(MCU_OFFSET_US)).unwrap()
}

fn telemetry(now_mcu_us: u64, domain: VehicleDomain) -> McuTelemetry {
    McuTelemetry {
        uptime_us: now_mcu_us,
        domain: Some(domain),
        param_status: bbwire::ParamLoadStatus::Loaded,
        active_authority: ControlAuthority::McuFailsafe,
        armed: false,
        arm_blockers: 0,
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
            ping_arrivals: Vec::new(),
            command_arrivals: Vec::new(),
        };
        'run: loop {
            let in_blackout = plan.blackout.contains(&tick);
            tokio::select! {
                biased;
                _ = stop.changed() => break,
                res = rx.read(&mut rx_buf) => {
                    let Ok(n) = res else { break };
                    if n == 0 { break; }
                    if in_blackout { continue; }
                    let step = ep.ingest_rx_bytes(mcu_us(boot), &rx_buf[..n]);
                    if step.pongs_queued > 0 {
                        report.ping_arrivals.push(Instant::now());
                    }
                    if let Some((_, cmd)) = step.latest_command {
                        report.commands_received.push(cmd);
                        report.command_arrivals.push(Instant::now());
                    }
                    while ep.has_pending_pong() {
                        let len = ep.encode_next_pong(mcu_us(boot), &mut wire).unwrap().unwrap().len();
                        if tx.write_all(&wire[..len]).await.is_err() {
                            // The companion side closed first (teardown).
                            break 'run;
                        }
                    }
                }
                _ = ticker.tick(), if tick < plan.ticks => {
                    tick += 1;
                    if in_blackout { continue; }
                    let now = mcu_us(boot);
                    if ep.is_hello_due(now) {
                        let len = ep.encode_hello(now, &mut wire).unwrap().len();
                        if tx.write_all(&wire[..len]).await.is_err() {
                            // The companion side closed first (teardown).
                            break 'run;
                        }
                    }
                    let mut frame = telemetry(now, plan.domain);
                    if tick == NONFINITE_TICK {
                        frame.quat_wxyz[0] = f32::NAN;
                        if let ImuTelemetry::Sample { body_rates_rad_s, .. } = &mut frame.imu {
                            body_rates_rad_s[1] = f32::INFINITY;
                        }
                    }
                    let len = ep.encode_telemetry(frame, &mut wire).unwrap().len();
                    if tx.write_all(&wire[..len]).await.is_err() {
                            // The companion side closed first (teardown).
                            break 'run;
                        }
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
        // The wire-decoded non-finite frame validated above; its bad values are recorded as null.
        let bad: Vec<_> = telem
            .iter()
            .filter(|(_, _, v)| v["quat_wxyz"][0].is_null())
            .collect();
        assert_eq!(bad.len(), 1, "{domain:?}");
        assert!(bad[0].2["body_rates_rad_s"][1].is_null());
        assert_eq!(
            bad[0].2["body_rates_rad_s"][0].as_f64().unwrap() as f32,
            0.01
        );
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

/// A live-output sink that blocks inside its first `log` call until released: the worst case of
/// a congested client, made observable (`calls` stays at 1 while blocked).
struct GateSink {
    id: foxglove::SinkId,
    state: std::sync::Mutex<GateState>,
    opened: std::sync::Condvar,
}

#[derive(Default)]
struct GateState {
    open: bool,
    calls: u64,
    logged_events: u64,
}

impl GateSink {
    fn new() -> std::sync::Arc<Self> {
        std::sync::Arc::new(Self {
            id: foxglove::SinkId::next(),
            state: std::sync::Mutex::default(),
            opened: std::sync::Condvar::new(),
        })
    }
    /// Blocks (bounded, in real time) until a forwarder call is held inside `log`.
    fn wait_entered(&self, timeout: Duration) -> bool {
        let st = self.state.lock().unwrap();
        let (st, _) = self
            .opened
            .wait_timeout_while(st, timeout, |st| st.calls == 0)
            .unwrap();
        st.calls > 0
    }

    fn open(&self) {
        self.state.lock().unwrap().open = true;
        self.opened.notify_all();
    }
}

impl foxglove::Sink for GateSink {
    fn id(&self) -> foxglove::SinkId {
        self.id
    }
    fn log(
        &self,
        channel: &foxglove::RawChannel,
        _msg: &[u8],
        _metadata: &foxglove::Metadata,
    ) -> Result<(), foxglove::FoxgloveError> {
        let mut st = self.state.lock().unwrap();
        st.calls += 1;
        self.opened.notify_all(); // wakes `wait_entered`
        if channel.topic() != TOPIC_DROPS {
            st.logged_events += 1;
        }
        while !st.open {
            st = self.opened.wait(st).unwrap();
        }
        Ok(())
    }
}

// spec: telemetry-mcap / Non-blocking trunk telemetry tap with counted drop-oldest loss
#[tokio::test(start_paused = true)]
async fn stalled_recorder_and_blocked_live_output_change_nothing_on_the_wire() {
    let plan = || PeerPlan {
        domain: VehicleDomain::Rover,
        ticks: 250,
        blackout: 0..0,
    };

    // Reference run: no tap.
    let (handle, mcu_side) = spawn_trunk(None);
    assert!(handle.tap_receiver().is_none());
    let mut first_tick = handle.health_receiver();
    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(mcu_side, plan(), stop_rx);
    // Same start as the tap run below.
    first_tick.changed().await.unwrap();
    let (base_snap, base_report) = run_session(handle, peer, stop_tx, 250).await;

    // Same run with an 8-slot tap whose recorder never reads until the trunk has shut down, a
    // live forwarder whose output blocks outright for the whole run, and a third consumer that
    // reads promptly to count what was published.
    let (handle, mcu_side) = spawn_trunk(Some(8));
    let health_rx = handle.health_receiver();
    let stalled = handle.tap_receiver().unwrap();
    let gate = GateSink::new();
    let live_ctx = foxglove::Context::new();
    live_ctx.add_sink(gate.clone());
    let forwarder = spawn_live_forwarder(&live_ctx, handle.tap_receiver().unwrap()).unwrap();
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
    // Establish the congestion before the run's clock moves. The writer's first tick publishes
    // health at t = 0 (awaiting it advances no virtual time); then block this thread, briefly and
    // in real time, until the forwarder is held inside the sink with that item. A forwarder that
    // never dispatches fails here.
    let mut first_tick = health_rx;
    first_tick.changed().await.unwrap();
    assert!(
        gate.wait_entered(Duration::from_secs(5)),
        "live output never entered"
    );
    let held_from = Instant::now();
    let (tap_snap, tap_report) = run_session(handle, peer, stop_tx, 250).await;
    let published = tally.await.unwrap();
    // Still held in that same first call: the output was blocked for the whole run, and every
    // MCU arrival below happened while it was.
    assert_eq!(gate.state.lock().unwrap().calls, 1);
    assert!(!gate.state.lock().unwrap().open);
    let during_hold = |arrivals: &[Instant]| arrivals.iter().filter(|t| **t >= held_from).count();
    assert_eq!(
        during_hold(&tap_report.command_arrivals),
        tap_report.command_arrivals.len()
    );
    assert_eq!(
        during_hold(&tap_report.ping_arrivals),
        tap_report.ping_arrivals.len()
    );

    // Tick deadlines at the MCU: with the recorder stalled for the whole run, every Ping arrives
    // within its 25 ms interval and every command within its 20 ms interval, on exactly the
    // no-tap schedule.
    let relative = |arrivals: &[Instant]| -> Vec<Duration> {
        arrivals.iter().map(|t| *t - arrivals[0]).collect()
    };
    assert!(tap_report.command_arrivals.len() > 40);
    assert!(max_gap(&tap_report.ping_arrivals) <= Duration::from_millis(25));
    assert!(max_gap(&tap_report.command_arrivals) <= Duration::from_millis(20));
    assert_eq!(
        relative(&tap_report.ping_arrivals),
        relative(&base_report.ping_arrivals)
    );
    assert_eq!(
        relative(&tap_report.command_arrivals),
        relative(&base_report.command_arrivals)
    );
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

    // Once the output unblocks, the forwarder drains and accounts for every item: what reached
    // the output plus what it counted as dropped is exactly what was published.
    gate.open();
    let live = forwarder.join().unwrap();
    assert!(live.dropped > 0);
    assert_eq!(
        gate.state.lock().unwrap().logged_events + live.dropped,
        published
    );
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

fn subscribe_msg(channel_id: u64) -> Message {
    Message::text(
        serde_json::json!({
            "op": "subscribe",
            "subscriptions": [{"id": 1, "channelId": channel_id}],
        })
        .to_string(),
    )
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
    let mut ws = foxglove_client(live.port()).await;

    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(
        mcu_side,
        PeerPlan {
            domain: VehicleDomain::SurfaceBoat,
            ticks: u32::MAX,
            blackout: 0..0,
        },
        stop_rx,
    );

    let mut saw_server_info = false;
    let mut telemetry_payloads = 0u32;
    let mut subscribed_at: Option<Instant> = None;
    let mut stage = tokio::time::interval(Duration::from_millis(20));
    let started = Instant::now();
    // Run 1.5 s past subscription with commands in flight.
    while subscribed_at.is_none_or(|t| t.elapsed() < Duration::from_millis(1_500)) {
        assert!(
            started.elapsed() < Duration::from_secs(10),
            "no live telemetry"
        );
        tokio::select! {
            _ = stage.tick() => {
                if handle.latest_health().clock_locked {
                    let _ = handle.set_command_mode(CompanionMode::HoldPosition);
                }
            }
            msg = ws.next() => match msg.unwrap().unwrap() {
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
                            for forbidden in
                                ["clientPublish", "parameters", "parametersSubscribe", "services"]
                            {
                                assert!(!caps.contains(&forbidden), "server offers {forbidden}");
                            }
                            saw_server_info = true;
                        }
                        "advertise" => {
                            for ch in v["channels"].as_array().unwrap() {
                                assert_eq!(ch["encoding"], "json");
                                assert_eq!(ch["schemaEncoding"], "jsonschema");
                                if ch["topic"] == TOPIC_TELEMETRY && subscribed_at.is_none() {
                                    let id = ch["id"].as_u64().unwrap();
                                    ws.send(subscribe_msg(id)).await.unwrap();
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
                                    subscribed_at = Some(Instant::now());
                                }
                            }
                        }
                        _ => {}
                    }
                }
                // opcode 0x01 messageData: u32 subscription id, u64 timestamp, payload.
                Message::Binary(bin) if bin.first() == Some(&0x01) => {
                    let v: serde_json::Value = serde_json::from_slice(&bin[13..]).unwrap();
                    assert_eq!(v["domain"], "SurfaceBoat");
                    assert!(v["uptime_us"].is_u64());
                    telemetry_payloads += 1;
                }
                _ => {}
            },
        }
    }
    assert!(saw_server_info);
    assert!(
        telemetry_payloads > 100,
        "only {telemetry_payloads} live payloads"
    );

    let snapshot = handle.shutdown().await;
    let _ = stop_tx.send(true);
    let report = peer.await.unwrap();
    let summary = live.stop().await;
    assert!(summary.messages > 0);
    // Every command the MCU received is the one this test staged: the client's publish attempt
    // produced none. (Deadline behaviour under a congested live output is the paused-clock
    // `stalled_recorder_and_blocked_live_output_change_nothing_on_the_wire` test.)
    assert!(snapshot.tx_commands_sent > 20);
    assert!(
        report
            .commands_received
            .iter()
            .all(|c| c.mode == CompanionMode::HoldPosition)
    );
}

/// An `AsyncWrite` that accepts `ok_writes` writes and then fails every write, like a serial
/// adapter unplugged mid-run.
struct FailingWriter {
    ok_writes: u32,
}

impl tokio::io::AsyncWrite for FailingWriter {
    fn poll_write(
        mut self: std::pin::Pin<&mut Self>,
        _: &mut std::task::Context<'_>,
        buf: &[u8],
    ) -> std::task::Poll<std::io::Result<usize>> {
        if self.ok_writes == 0 {
            return std::task::Poll::Ready(Err(std::io::ErrorKind::BrokenPipe.into()));
        }
        self.ok_writes -= 1;
        std::task::Poll::Ready(Ok(buf.len()))
    }
    fn poll_flush(
        self: std::pin::Pin<&mut Self>,
        _: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::task::Poll::Ready(Ok(()))
    }
    fn poll_shutdown(
        self: std::pin::Pin<&mut Self>,
        _: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::task::Poll::Ready(Ok(()))
    }
}

/// The last `/trunk/health` record, after checking the channel's `log_time` never decreases
/// through closure (health has two producers: reader on EOF, writer every tick).
fn last_health(rb: &ReadBack) -> &serde_json::Value {
    let health = &rb.by_topic[TOPIC_HEALTH];
    assert!(
        health.windows(2).all(|w| w[0].0 <= w[1].0),
        "health log_time decreases"
    );
    &health.last().unwrap().2
}

// spec: telemetry-mcap / Non-blocking trunk telemetry tap with counted drop-oldest loss
#[tokio::test(start_paused = true)]
async fn recording_ends_with_the_closed_link_snapshot_on_eof_and_writer_failure() {
    // Reader EOF: the MCU side goes away after 50 telemetry ticks.
    let (handle, mcu_side) = spawn_trunk(Some(4096));
    let rx = handle.tap_receiver().unwrap();
    let recorder = McapRecorder::new(Cursor::new(Vec::new()), 1, 0, 0).unwrap();
    let recorder = std::thread::spawn(move || run_mcap_recorder(rx, recorder));
    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(
        mcu_side,
        PeerPlan {
            domain: VehicleDomain::Rover,
            ticks: u32::MAX,
            blackout: 0..0,
        },
        stop_rx,
    );
    tokio::time::sleep(Duration::from_millis(200)).await;
    let _ = stop_tx.send(true);
    peer.await.unwrap();
    let mut health = handle.health_receiver();
    health.wait_for(|h| h.transport_closed).await.unwrap();
    let snapshot = handle.shutdown().await;
    assert!(snapshot.transport_closed);
    let (cursor, _) = recorder.join().unwrap().unwrap();
    let rb = read_back(&cursor.into_inner());
    assert_eq!(last_health(&rb)["transport_closed"], true);
    assert_eq!(last_health(&rb)["state"], "Stale");

    // Writer failure: the companion's TX side breaks after three frames.
    let (comp_side, mcu_side) = tokio::io::duplex(8192);
    let (comp_rx, _comp_tx) = tokio::io::split(comp_side);
    let cfg = TrunkConfig {
        tap_capacity: Some(4096),
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rx, FailingWriter { ok_writes: 3 }, cfg).unwrap();
    let rx = handle.tap_receiver().unwrap();
    let recorder = McapRecorder::new(Cursor::new(Vec::new()), 1, 0, 0).unwrap();
    let recorder = std::thread::spawn(move || run_mcap_recorder(rx, recorder));
    let mut health = handle.health_receiver();
    health.wait_for(|h| h.transport_closed).await.unwrap();
    let snapshot = handle.shutdown().await;
    assert!(snapshot.transport_closed);
    drop(mcu_side);
    let (cursor, _) = recorder.join().unwrap().unwrap();
    let rb = read_back(&cursor.into_inner());
    assert_eq!(last_health(&rb)["transport_closed"], true);
}

// spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
#[tokio::test(start_paused = true)]
async fn stop_request_on_an_unlimited_run_finalizes_the_recording() {
    let (handle, mcu_side) = spawn_trunk(Some(4096));
    let rx = handle.tap_receiver().unwrap();
    let recorder = McapRecorder::new(Cursor::new(Vec::new()), 42, 0, 0).unwrap();
    let recorder = std::thread::spawn(move || run_mcap_recorder(rx, recorder));
    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(
        mcu_side,
        PeerPlan {
            domain: VehicleDomain::Quadcopter,
            ticks: u32::MAX,
            blackout: 0..0,
        },
        stop_rx,
    );
    // No duration and an open transport: only the stop request (SIGINT/SIGTERM in the CLI) ends it.
    let outcome = bbnav::drive_trunk_until_exit_or(
        handle,
        None,
        tokio::time::sleep(Duration::from_millis(400)),
    )
    .await;
    assert!(!outcome.snapshot.transport_closed);
    assert!(outcome.healthy);
    let _ = stop_tx.send(true);
    peer.await.unwrap();
    let (cursor, _) = recorder.join().unwrap().unwrap();
    let buf = cursor.into_inner();
    let summary = mcap::Summary::read(&buf)
        .unwrap()
        .expect("finalized file has a summary");
    let messages = summary.stats.as_ref().unwrap().message_count;
    assert!(messages > 0);
    // Chunks batch many messages (64 KiB each), not one chunk per message.
    let chunks = u64::try_from(summary.chunk_indexes.len()).unwrap();
    assert!(
        chunks >= 1 && chunks * 20 < messages,
        "{chunks} chunks for {messages} messages"
    );
    let rb = read_back(&buf);
    assert_eq!(rb.metadata["vehicle"]["sysid"], "42");
    assert_eq!(rb.metadata["vehicle"]["domain"], "Quadcopter");
    assert!(count(&rb, TOPIC_TELEMETRY) > 50);
}

/// A recording sink that accepts writes until `fail` is set, then fails every write (disk full).
struct FailingFile {
    inner: Cursor<Vec<u8>>,
    fail: std::sync::Arc<std::sync::atomic::AtomicBool>,
}

impl std::io::Write for FailingFile {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        if self.fail.load(std::sync::atomic::Ordering::SeqCst) {
            return Err(std::io::Error::other("disk full"));
        }
        std::io::Write::write(&mut self.inner, buf)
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

// spec: telemetry-mcap / Non-blocking trunk telemetry tap with counted drop-oldest loss
#[tokio::test]
async fn disk_fault_is_reported_mid_run_while_the_trunk_keeps_pinging() {
    let (handle, mcu_side) = spawn_trunk(Some(4096));
    let fail = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let sink = FailingFile {
        inner: Cursor::new(Vec::new()),
        fail: fail.clone(),
    };
    let recorder = McapRecorder::new(sink, 1, 0, 0).unwrap();
    // Header, schemas and clock metadata are written; the first chunk write will fail.
    fail.store(true, std::sync::atomic::Ordering::SeqCst);
    let (err_tx, mut err_rx) = tokio::sync::mpsc::unbounded_channel();
    let recorder = spawn_mcap_recorder(handle.tap_receiver().unwrap(), recorder, move |err| {
        let _ = err_tx.send(err.to_string());
    });
    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(
        mcu_side,
        PeerPlan {
            domain: VehicleDomain::Rover,
            ticks: u32::MAX,
            blackout: 0..0,
        },
        stop_rx,
    );
    let err = tokio::time::timeout(Duration::from_secs(10), err_rx.recv())
        .await
        .expect("disk fault reported during the run")
        .unwrap();
    assert!(err.contains("I/O error"), "{err}");
    // Reported while the link is up and the trunk still running.
    let at_report = handle.latest_health();
    assert!(!at_report.transport_closed);
    tokio::time::sleep(Duration::from_millis(200)).await;
    let snapshot = handle.shutdown().await;
    let _ = stop_tx.send(true);
    peer.await.unwrap();
    assert!(snapshot.tx_pings_sent > at_report.tx_pings_sent + 4);
    assert!(recorder.join().unwrap().is_err());
}

// spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
#[tokio::test(start_paused = true)]
async fn multi_boot_recording_preserves_first_seen_domain_and_build_id() {
    const FIRST_BUILD_ID: u64 = 0x1111_2222_3333_4444;
    const SECOND_BUILD_ID: u64 = 0x5555_6666_7777_8888;

    let (handle, mcu_side) = spawn_trunk(Some(4096));
    let rx = handle.tap_receiver().unwrap();
    let recorder =
        McapRecorder::new(Cursor::new(Vec::new()), 9, 1_700_000_000_000_000_000, 0).unwrap();
    let recorder = std::thread::spawn(move || run_mcap_recorder(rx, recorder));

    let mut health_rx = handle.health_receiver();
    let mut telem_rx = handle.telemetry_receiver();

    // Let at least one writer tick record an unidentified health snapshot before the first Hello.
    tokio::time::sleep(Duration::from_millis(30)).await;
    assert_eq!(handle.latest_health().peer_build_id, None);

    let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);
    // Drain companion TX traffic (Pings / Hellos) so the duplex buffer never fills.
    let drain = tokio::spawn(async move {
        let mut sink = [0u8; 256];
        while let Ok(n) = mcu_rx.read(&mut sink).await {
            if n == 0 {
                break;
            }
        }
    });

    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let send_frame = |frame: &McuFrame, wire: &mut [u8; MAX_WIRE_FRAME_LEN]| -> Vec<u8> {
        encode_mcu_frame(frame, wire).unwrap().to_vec()
    };

    // Boot 1: identified Hello #1 + Rover telemetry.
    let hello_1 = send_frame(
        &McuFrame::Hello(HelloFrame {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: WIRE_SCHEMA_HASH,
            build_id: FIRST_BUILD_ID,
            session_nonce: 1,
            last_arm_seq: None,
        }),
        &mut wire,
    );
    mcu_tx.write_all(&hello_1).await.unwrap();
    for i in 0..5u64 {
        let telem = send_frame(
            &McuFrame::Telemetry(telemetry(100_000 + i * 4_000, VehicleDomain::Rover)),
            &mut wire,
        );
        mcu_tx.write_all(&telem).await.unwrap();
        tokio::time::sleep(TELEM_PERIOD).await;
    }
    health_rx
        .wait_for(|h| h.peer_build_id == Some(FIRST_BUILD_ID))
        .await
        .unwrap();
    telem_rx
        .wait_for(|t| t.is_some_and(|t| t.domain == Some(VehicleDomain::Rover)))
        .await
        .unwrap();
    // Advance past at least two writer ticks so /trunk/health records FIRST_BUILD_ID on the tap.
    tokio::time::sleep(Duration::from_millis(50)).await;

    // Boot 2: MCU reboot / build change with Hello #2 + SurfaceBoat telemetry.
    let hello_2 = send_frame(
        &McuFrame::Hello(HelloFrame {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: WIRE_SCHEMA_HASH,
            build_id: SECOND_BUILD_ID,
            session_nonce: 2,
            last_arm_seq: None,
        }),
        &mut wire,
    );
    mcu_tx.write_all(&hello_2).await.unwrap();
    for i in 0..5u64 {
        let telem = send_frame(
            &McuFrame::Telemetry(telemetry(50_000 + i * 4_000, VehicleDomain::SurfaceBoat)),
            &mut wire,
        );
        mcu_tx.write_all(&telem).await.unwrap();
        tokio::time::sleep(TELEM_PERIOD).await;
    }
    health_rx
        .wait_for(|h| h.peer_build_id == Some(SECOND_BUILD_ID))
        .await
        .unwrap();
    telem_rx
        .wait_for(|t| t.is_some_and(|t| t.domain == Some(VehicleDomain::SurfaceBoat)))
        .await
        .unwrap();
    // Advance past at least two writer ticks so /trunk/health records SECOND_BUILD_ID on the tap.
    tokio::time::sleep(Duration::from_millis(50)).await;

    let snapshot = handle.shutdown().await;
    assert_eq!(snapshot.rx_hello_frames, 2);
    assert_eq!(snapshot.peer_build_id, Some(SECOND_BUILD_ID));
    drop(mcu_tx);
    drain.await.unwrap();

    let (cursor, summary) = recorder.join().unwrap().unwrap();
    assert_eq!(summary.dropped, 0);
    let rb = read_back(&cursor.into_inner());

    // Vehicle metadata keeps the first observed domain and first observed build ID together.
    let vehicle = &rb.metadata["vehicle"];
    assert_eq!(vehicle["sysid"], "9");
    assert_eq!(vehicle["domain"], "Rover");
    assert_eq!(vehicle["peer_build_id"], "1111222233334444");

    // Per-event /trunk/health messages preserve unidentified -> build 1 -> build 2 in order.
    let health_ids: Vec<Option<&str>> = rb.by_topic[TOPIC_HEALTH]
        .iter()
        .map(|(_, _, v)| v["peer_build_id"].as_str())
        .collect();
    let first_null = health_ids
        .iter()
        .position(Option::is_none)
        .expect("unidentified health before first Hello");
    let first_id1 = health_ids
        .iter()
        .position(|id| *id == Some("1111222233334444"))
        .expect("first build ID on /trunk/health");
    let first_id2 = health_ids
        .iter()
        .position(|id| *id == Some("5555666677778888"))
        .expect("second build ID on /trunk/health");
    assert!(first_null < first_id1 && first_id1 < first_id2);
    assert!(
        health_ids[first_id2..]
            .iter()
            .all(|id| *id == Some("5555666677778888"))
    );

    // Per-event /mcu/telemetry messages preserve Rover followed by SurfaceBoat in order.
    let domains: Vec<&str> = rb.by_topic[TOPIC_TELEMETRY]
        .iter()
        .map(|(_, _, v)| v["domain"].as_str().unwrap())
        .collect();
    assert_eq!(domains.len(), 10);
    assert!(domains[..5].iter().all(|d| *d == "Rover"));
    assert!(domains[5..].iter().all(|d| *d == "SurfaceBoat"));
}

// spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
#[tokio::test(start_paused = true)]
async fn coalesced_two_hello_write_records_first_non_null_build_id_delivered_to_recorder() {
    const FIRST_BUILD_ID: u64 = 0x1111_2222_3333_4444;
    const SECOND_BUILD_ID: u64 = 0x5555_6666_7777_8888;

    let (handle, mcu_side) = spawn_trunk(Some(4096));
    let rx = handle.tap_receiver().unwrap();
    let recorder =
        McapRecorder::new(Cursor::new(Vec::new()), 10, 1_700_000_000_000_000_000, 0).unwrap();
    let recorder = std::thread::spawn(move || run_mcap_recorder(rx, recorder));

    // Let at least one writer tick publish an unidentified health snapshot before any Hello.
    tokio::time::sleep(Duration::from_millis(30)).await;
    assert_eq!(handle.latest_health().peer_build_id, None);

    let (mut mcu_rx, mut mcu_tx) = tokio::io::split(mcu_side);
    let drain = tokio::spawn(async move {
        let mut sink = [0u8; 256];
        while let Ok(n) = mcu_rx.read(&mut sink).await {
            if n == 0 {
                break;
            }
        }
    });

    // Pack Hello #1, Rover telemetry, Hello #2, and SurfaceBoat telemetry into a single write so
    // the trunk reader ingests all four frames under one lock before any health tick publishes.
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let mut coalesced = Vec::new();
    for frame in [
        McuFrame::Hello(HelloFrame {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: WIRE_SCHEMA_HASH,
            build_id: FIRST_BUILD_ID,
            session_nonce: 1,
            last_arm_seq: None,
        }),
        McuFrame::Telemetry(telemetry(100_000, VehicleDomain::Rover)),
        McuFrame::Hello(HelloFrame {
            wire_version: WIRE_PROTOCOL_VERSION,
            schema_hash: WIRE_SCHEMA_HASH,
            build_id: SECOND_BUILD_ID,
            session_nonce: 2,
            last_arm_seq: None,
        }),
        McuFrame::Telemetry(telemetry(50_000, VehicleDomain::SurfaceBoat)),
    ] {
        coalesced.extend_from_slice(encode_mcu_frame(&frame, &mut wire).unwrap());
    }
    assert!(
        coalesced.len() <= 512,
        "coalesced frames ({} B) must fit in one trunk reader read",
        coalesced.len()
    );
    mcu_tx.write_all(&coalesced).await.unwrap();

    // Advance past multiple 20 ms writer ticks so the tap receives health snapshots.
    tokio::time::sleep(Duration::from_millis(100)).await;

    let snapshot = handle.shutdown().await;
    assert_eq!(snapshot.rx_hello_frames, 2);
    assert_eq!(snapshot.rx_telemetry_frames, 2);
    assert_eq!(snapshot.peer_build_id, Some(SECOND_BUILD_ID));
    drop(mcu_tx);
    drain.await.unwrap();

    let (cursor, summary) = recorder.join().unwrap().unwrap();
    assert_eq!(summary.dropped, 0);
    let rb = read_back(&cursor.into_inner());

    // Both valid telemetry frames reach /mcu/telemetry in order; vehicle.domain keeps the first.
    let domains: Vec<&str> = rb.by_topic[TOPIC_TELEMETRY]
        .iter()
        .map(|(_, _, v)| v["domain"].as_str().unwrap())
        .collect();
    assert_eq!(domains, ["Rover", "SurfaceBoat"]);

    // Because both Hellos were ingested before any health tick ran, the tap delivered nulls
    // followed only by SECOND_BUILD_ID; vehicle.peer_build_id matches that first delivered ID.
    let health_ids: Vec<Option<&str>> = rb.by_topic[TOPIC_HEALTH]
        .iter()
        .map(|(_, _, v)| v["peer_build_id"].as_str())
        .collect();
    let first_null = health_ids
        .iter()
        .position(Option::is_none)
        .expect("unidentified health before coalesced write");
    let first_non_null_pos = health_ids
        .iter()
        .position(Option::is_some)
        .expect("identified health after coalesced write");
    assert!(first_null < first_non_null_pos);
    let first_delivered_id = health_ids[first_non_null_pos].unwrap();
    assert_eq!(first_delivered_id, "5555666677778888");
    assert!(
        health_ids[first_non_null_pos..]
            .iter()
            .all(|id| *id == Some("5555666677778888"))
    );

    let vehicle = &rb.metadata["vehicle"];
    assert_eq!(vehicle["sysid"], "10");
    assert_eq!(vehicle["domain"], "Rover");
    assert_eq!(vehicle["peer_build_id"], first_delivered_id);
}

struct DelayedWriteObservation {
    cmd: CompanionCommand,
    entered: Instant,
    completed: Instant,
    delay: Duration,
}

struct ActiveDelayedCommand {
    cmd: CompanionCommand,
    entered: Instant,
    delay: Duration,
    sleep: std::pin::Pin<Box<tokio::time::Sleep>>,
}

/// Test-only `AsyncWrite` wrapper that delays `CompanionFrame::Command` writes according to a
/// scripted delay schedule (passing `Ping`/`Hello`/resync bytes immediately) and independently
/// records `(entered, completed)` instants around each completed command write.
struct DelayedCommandWriter<W> {
    inner: W,
    accepted_delays: Vec<Duration>,
    overflow_delay: Duration,
    commands_seen: usize,
    active: Option<ActiveDelayedCommand>,
    attempted: std::sync::Arc<std::sync::Mutex<Vec<CompanionCommand>>>,
    observations: std::sync::Arc<std::sync::Mutex<Vec<DelayedWriteObservation>>>,
}

impl<W: tokio::io::AsyncWrite + Unpin> tokio::io::AsyncWrite for DelayedCommandWriter<W> {
    fn poll_write(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
        buf: &[u8],
    ) -> std::task::Poll<std::io::Result<usize>> {
        if let Ok(bbwire::CompanionFrame::Command(cmd)) = bbwire::decode_companion_frame(buf) {
            let same_active = self.active.as_ref().is_some_and(|a| a.cmd.seq == cmd.seq);
            if !same_active {
                let idx = self.commands_seen;
                self.commands_seen += 1;
                let delay = self
                    .accepted_delays
                    .get(idx)
                    .copied()
                    .unwrap_or(self.overflow_delay);
                let entered = Instant::now();
                self.attempted.lock().unwrap().push(cmd);
                self.active = Some(ActiveDelayedCommand {
                    cmd,
                    entered,
                    delay,
                    sleep: Box::pin(tokio::time::sleep(delay)),
                });
            }
            if let Some(active) = self.active.as_mut() {
                if active.sleep.as_mut().poll(cx).is_pending() {
                    return std::task::Poll::Pending;
                }
            }
            let res = std::pin::Pin::new(&mut self.inner).poll_write(cx, buf);
            if let std::task::Poll::Ready(Ok(n)) = res {
                let completed = Instant::now();
                if let Some(active) = self.active.take() {
                    self.observations
                        .lock()
                        .unwrap()
                        .push(DelayedWriteObservation {
                            cmd: active.cmd,
                            entered: active.entered,
                            completed,
                            delay: active.delay,
                        });
                }
                return std::task::Poll::Ready(Ok(n));
            }
            return res;
        }
        self.active = None;
        std::pin::Pin::new(&mut self.inner).poll_write(cx, buf)
    }

    fn poll_flush(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.inner).poll_flush(cx)
    }

    fn poll_shutdown(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<std::io::Result<()>> {
        std::pin::Pin::new(&mut self.inner).poll_shutdown(cx)
    }
}

// spec: telemetry-mcap / Recorder clock semantics and vehicle identity metadata
#[tokio::test(start_paused = true)]
async fn delayed_command_write_logs_completion_window_and_excludes_timeouts() {
    let test_boot = Instant::now();
    let (comp_side, mcu_side) = tokio::io::duplex(8192);
    let (comp_rx, comp_tx) = tokio::io::split(comp_side);

    let attempted = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let observations = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
    let delayed_tx = DelayedCommandWriter {
        inner: comp_tx,
        // Two delayed writes inside the 50 ms default write timeout, then an 80 ms stall that times out.
        accepted_delays: vec![Duration::from_millis(25), Duration::from_millis(30)],
        overflow_delay: Duration::from_millis(80),
        commands_seen: 0,
        active: None,
        attempted: attempted.clone(),
        observations: observations.clone(),
    };

    let cfg = TrunkConfig {
        tap_capacity: Some(4096),
        ..TrunkConfig::default()
    };
    let handle = spawn_companion_trunk_io(comp_rx, delayed_tx, cfg).unwrap();
    let rx = handle.tap_receiver().unwrap();
    let recorder =
        McapRecorder::new(Cursor::new(Vec::new()), 7, 1_700_000_000_000_000_000, 0).unwrap();
    let recorder = std::thread::spawn(move || run_mcap_recorder(rx, recorder));

    let (stop_tx, stop_rx) = watch::channel(false);
    let peer = spawn_peer(
        mcu_side,
        PeerPlan {
            domain: VehicleDomain::Rover,
            ticks: 400,
            blackout: 0..0,
        },
        stop_rx,
    );

    // Command 1 (staged before ClockSync locks at t = 0, 25 ms delayed write):
    // once ClockSync locks, its conservatively backdated producer_mcu_us maps below zero on the
    // companion clock, so publish_time falls back to log_time while raw producer_mcu_us and
    // clock_offset_us remain intact.
    assert!(handle.set_command_mode(CompanionMode::HoldPosition));
    let mut health_rx = handle.health_receiver();
    tokio::time::timeout(Duration::from_secs(2), async {
        while !health_rx.borrow_and_update().clock_locked {
            health_rx.changed().await.unwrap();
        }
    })
    .await
    .expect("clock sync locks");

    tokio::time::timeout(Duration::from_secs(2), async {
        while health_rx.borrow_and_update().tx_commands_sent < 1 {
            health_rx.changed().await.unwrap();
        }
    })
    .await
    .expect("first pre-lock startup delayed command delivered");

    // Command 2 (staged after ClockSync lock, 30 ms delayed write -> representable publish_time)
    assert!(handle.set_command_mode(CompanionMode::AutonomousVelocity {
        vx_m_s: 1.25,
        vy_m_s: 0.0,
        vz_m_s: 0.0,
        yaw_rate_rad_s: -0.1,
    }));
    tokio::time::timeout(Duration::from_secs(2), async {
        while health_rx.borrow_and_update().tx_commands_sent < 2 {
            health_rx.changed().await.unwrap();
        }
    })
    .await
    .expect("second representable delayed command delivered");

    // Command 3 (80 ms delay > 50 ms default write timeout -> must time out and stay excluded)
    assert!(handle.set_command_mode(CompanionMode::HoldPosition));
    tokio::time::timeout(Duration::from_secs(2), async {
        while health_rx.borrow_and_update().tx_write_timeouts < 1 {
            health_rx.changed().await.unwrap();
        }
    })
    .await
    .expect("third stalled command timed out");
    handle.clear_command_mode();

    let snapshot = handle.shutdown().await;
    let _ = stop_tx.send(true);
    let report = peer.await.unwrap();
    let (cursor, summary) = recorder.join().unwrap().unwrap();
    assert_eq!(summary.dropped, 0);

    let rb = read_back(&cursor.into_inner());
    let obs = observations.lock().unwrap();
    let att = attempted.lock().unwrap();

    assert_eq!(obs.len(), 2, "exactly two delayed writes succeeded");
    assert!(
        att.len() >= 3,
        "at least one additional command write timed out"
    );
    assert_eq!(snapshot.tx_commands_sent, 2);
    assert!(snapshot.tx_write_timeouts >= 1);

    let recorded_cmds = &rb.by_topic[TOPIC_COMMAND];
    assert_eq!(
        recorded_cmds.len(),
        2,
        "timed-out command write must be excluded from /companion/command"
    );
    assert_eq!(report.commands_received.len(), 2);

    for (idx, ((log_ns, publish_ns, json), o)) in recorded_cmds.iter().zip(obs.iter()).enumerate() {
        let entered_ns = u64::try_from((o.entered - test_boot).as_nanos()).unwrap();
        let completed_ns = u64::try_from((o.completed - test_boot).as_nanos()).unwrap();
        let delay_ns = u64::try_from(o.delay.as_nanos()).unwrap();

        // log_time must land in the independently observed write-completion window, not before the delay.
        assert!(
            *log_ns >= completed_ns && *log_ns <= completed_ns + 1_000_000,
            "cmd {idx}: log_time {log_ns} outside completion window [{completed_ns}, {}]",
            completed_ns + 1_000_000
        );
        assert!(
            *log_ns >= entered_ns + delay_ns,
            "cmd {idx}: log_time {log_ns} did not advance past pre-write {entered_ns} + delay {delay_ns}"
        );

        // Original wire producer_mcu_us and encode-time clock_offset_us are always preserved.
        assert_eq!(json["seq"].as_u64().unwrap(), u64::from(o.cmd.seq));
        assert_eq!(
            json["producer_mcu_us"].as_u64().unwrap(),
            o.cmd.producer_mcu_us
        );
        assert_eq!(report.commands_received[idx], o.cmd);

        let offset = json["clock_offset_us"]
            .as_i64()
            .expect("command carries encode-time clock offset");
        let mapped_us = i128::from(o.cmd.producer_mcu_us) - i128::from(offset);

        if idx == 0 {
            // Pre-lock startup command: backdated producer_mcu_us maps below zero, so publish_time
            // falls back to log_time while raw producer_mcu_us and clock_offset_us stay intact.
            assert!(
                mapped_us < 0,
                "cmd 0: expected pre-epoch negative mapping, got {mapped_us} us (producer={}, offset={offset})",
                o.cmd.producer_mcu_us
            );
            assert_eq!(
                *publish_ns, *log_ns,
                "cmd 0: pre-epoch mapping must fall back to log_time"
            );
        } else {
            // Representable post-lock command: publish_time stays anchored to the pre-write
            // producer stamp, exposing the 30 ms write delay in log_time - publish_time.
            let mapped_ns = u64::try_from(mapped_us * 1_000)
                .expect("post-lock command mapping fits unsigned nanoseconds");
            assert_eq!(*publish_ns, mapped_ns);
            assert!(
                *publish_ns <= entered_ns + 1_000_000,
                "cmd {idx}: publish_time {publish_ns} shifted past pre-write entry {entered_ns}"
            );
            assert!(
                log_ns.saturating_sub(*publish_ns) >= delay_ns - 1_000_000,
                "cmd {idx}: log_time - publish_time ({}) understated write delay {delay_ns}",
                log_ns.saturating_sub(*publish_ns)
            );
        }
    }

    // Verify timed-out command seq(s) never appear in /companion/command.
    let recorded_seqs: Vec<u64> = recorded_cmds
        .iter()
        .map(|(_, _, v)| v["seq"].as_u64().unwrap())
        .collect();
    for timed_out in &att[2..] {
        assert!(
            !recorded_seqs.contains(&u64::from(timed_out.seq)),
            "timed-out seq {} leaked into /companion/command",
            timed_out.seq
        );
    }
}

// spec: telemetry-mcap / Derived board power telemetry fields on `/trunk/health` `.mcap` and Foxglove channels
#[tokio::test]
async fn trunk_health_power_telemetry_validates_mcap_and_readonly_foxglove_schemas() {
    use bbnav::{LinkHealthState, PowerTelemetry, TrunkTapEvent};
    use tokio::sync::broadcast;

    let base_snap = |power: PowerTelemetry| TrunkHealthSnapshot {
        state: LinkHealthState::Healthy,
        transport_closed: false,
        clock_locked: true,
        offset_us: Some(100_000),
        last_rtt_us: Some(400),
        valid_clock_samples: 5,
        rejected_clock_samples: 0,
        rx_frames_ok: 20,
        rx_telemetry_frames: 15,
        rx_pong_frames: 4,
        rx_hello_frames: 1,
        rx_decode_errors: 0,
        rx_schema_mismatches: 0,
        rx_wrong_direction: 0,
        unmatched_pongs: 0,
        tx_pings_sent: 4,
        tx_hellos_sent: 1,
        tx_commands_sent: 0,
        tx_write_timeouts: 0,
        last_rx_age_us: Some(1_000),
        peer_build_id: Some(0xABCD_1234),
        mcu_domain: Some(VehicleDomain::Biped),
        mcu_param_status: Some(bbwire::ParamLoadStatus::Loaded),
        mcu_crc_error_count: 0,
        mcu_schema_mismatch_count: 0,
        mcu_failsafe_count: 0,
        mcu_max_loop_dt_us: 1_000,
        mcu_imu_available: true,
        mcu_imu_latest_ok: true,
        mcu_imu_sample_age_us: Some(500),
        mcu_imu_fault_count: 0,
        power,
    };

    let fixtures = [
        PowerTelemetry::Unavailable,
        PowerTelemetry::Sample {
            voltage_mv: 11_100,
            current_ma: None,
        },
        PowerTelemetry::Sample {
            voltage_mv: 50_400,
            current_ma: Some(-12_500),
        },
        PowerTelemetry::Sample {
            voltage_mv: 75_000,
            current_ma: Some(100_000),
        },
        PowerTelemetry::Sample {
            voltage_mv: 16_000,
            current_ma: Some(0),
        },
    ];

    let (tap_tx, mcap_rx) = broadcast::channel::<TrunkTapEvent>(64);
    let fg_rx = tap_tx.subscribe();

    let live = start_foxglove_live("127.0.0.1:0".parse().unwrap(), fg_rx)
        .await
        .expect("start read-only foxglove server");
    let mut ws = foxglove_client(live.port()).await;

    // Read serverInfo and channel advertisement; assert zero client-publish/param/service caps.
    let mut health_channel_id: Option<u64> = None;
    let mut health_schema: Option<serde_json::Value> = None;
    let mut saw_server_info = false;
    while !saw_server_info || health_channel_id.is_none() {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("foxglove handshake timeout")
            .expect("ws stream open")
            .expect("ws frame");
        if let Message::Text(txt) = msg {
            let v: serde_json::Value = serde_json::from_str(&txt).expect("valid ws json");
            match v["op"].as_str() {
                Some("serverInfo") => {
                    saw_server_info = true;
                    let caps = v["capabilities"].as_array().expect("capabilities array");
                    for forbidden in [
                        "clientPublish",
                        "parameters",
                        "parametersSubscribe",
                        "services",
                    ] {
                        assert!(
                            !caps.iter().any(|c| c.as_str() == Some(forbidden)),
                            "read-only Foxglove must not advertise {forbidden}"
                        );
                    }
                }
                Some("advertise") => {
                    for ch in v["channels"].as_array().expect("channels array") {
                        if ch["topic"].as_str() == Some(TOPIC_HEALTH) {
                            health_channel_id = ch["id"].as_u64();
                            let schema_str = ch["schema"].as_str().expect("health schema");
                            health_schema =
                                Some(serde_json::from_str(schema_str).expect("health schema json"));
                        }
                    }
                }
                _ => {}
            }
        }
    }
    let ch_id = health_channel_id.expect("/trunk/health advertised");
    let fg_validator = jsonschema::validator_for(health_schema.as_ref().unwrap())
        .expect("compile foxglove /trunk/health schema");

    // Subscribe to /trunk/health before publishing fixtures.
    ws.send(Message::Text(
        serde_json::json!({
            "op": "subscribe",
            "subscriptions": [{ "id": 1, "channelId": ch_id }]
        })
        .to_string()
        .into(),
    ))
    .await
    .expect("subscribe /trunk/health");
    tokio::time::sleep(Duration::from_millis(30)).await;

    let recorder = McapRecorder::new(Cursor::new(Vec::new()), 1, 1_700_000_000_000_000_000, 0)
        .expect("new mcap recorder");
    let rec_handle = spawn_mcap_recorder(mcap_rx, recorder, |err| {
        panic!("unexpected mcap error: {err}")
    });

    for (idx, &power) in fixtures.iter().enumerate() {
        let _ = tap_tx.send(TrunkTapEvent::Health {
            companion_us: 100_000 + (idx as u64) * 20_000,
            health: base_snap(power),
        });
    }

    // Collect all 5 /trunk/health binary messages from Foxglove WS and validate against schema.
    let mut fg_records = Vec::new();
    while fg_records.len() < fixtures.len() {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("foxglove message timeout")
            .expect("ws open")
            .expect("ws frame");
        if let Message::Binary(bin) = msg
            && bin.first() == Some(&1u8)
            && bin.len() > 13
        {
            let sub_id = u32::from_le_bytes(bin[1..5].try_into().unwrap());
            if sub_id == 1 {
                let json: serde_json::Value =
                    serde_json::from_slice(&bin[13..]).expect("valid /trunk/health json");
                fg_validator
                    .validate(&json)
                    .expect("foxglove /trunk/health must match embedded jsonschema");
                fg_records.push(json);
            }
        }
    }

    drop(tap_tx);
    let _ = ws.close(None).await;
    let _ = live.stop().await;
    let (cursor, summary) = rec_handle.join().unwrap().unwrap();
    assert_eq!(summary.dropped, 0);

    // Independent MCAP reader validates every message against embedded jsonschema.
    let rb = read_back(&cursor.into_inner());
    let mcap_records = &rb.by_topic[TOPIC_HEALTH];
    assert_eq!(mcap_records.len(), fixtures.len());

    let expected: [(bool, Option<u64>, Option<i64>); 5] = [
        (false, None, None),
        (true, Some(11_100), None),
        (true, Some(50_400), Some(-12_500)),
        (true, Some(75_000), Some(100_000)),
        (true, Some(16_000), Some(0)),
    ];

    for (idx, (exp_avail, exp_v, exp_i)) in expected.iter().enumerate() {
        for json in [&mcap_records[idx].2, &fg_records[idx]] {
            assert_eq!(json["power_available"].as_bool(), Some(*exp_avail));
            assert_eq!(json["battery_voltage_mv"].as_u64(), *exp_v);
            assert_eq!(json["battery_current_ma"].as_i64(), *exp_i);
            assert_eq!(
                json["power_available"].as_bool().unwrap(),
                json["battery_voltage_mv"].is_u64(),
                "power_available must always agree with battery_voltage_mv presence"
            );
        }
    }
}

// spec: telemetry-mcap / Wire v8 arm_blockers and /mcu/param_snapshot observability in .mcap and Foxglove
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn wire_v8_arm_blockers_and_param_snapshot_validate_in_mcap_and_readonly_foxglove() {
    use bbnav::TrunkTapEvent;
    use bbnav::mcap_log::{
        TOPIC_JOINT_TELEMETRY, TOPIC_PARAM_SNAPSHOT, TOPIC_POLICY_ACTION, TOPIC_POLICY_OBSERVATION,
        channel_specs,
    };
    use bbwire::{ParamLoadStatus, ParamSnapshot, ParamSnapshotValues};

    // 1. Verify all 7 prior trunk channel names stay intact, `/mcu/param_snapshot` is the 8th
    //    channel, and `/trunk/health` keeps its schema without duplicate blocker/snapshot fields.
    let specs = channel_specs();
    let topics: Vec<&str> = specs.iter().map(|s| s.topic).collect();
    assert_eq!(
        topics,
        [
            TOPIC_TELEMETRY,
            TOPIC_COMMAND,
            TOPIC_HEALTH,
            TOPIC_DROPS,
            TOPIC_POLICY_OBSERVATION,
            TOPIC_POLICY_ACTION,
            TOPIC_JOINT_TELEMETRY,
            TOPIC_PARAM_SNAPSHOT,
        ]
    );
    let health_schema: serde_json::Value = serde_json::from_slice(&specs[2].schema_json).unwrap();
    let health_props = health_schema["properties"].as_object().unwrap();
    assert!(!health_props.contains_key("mcu_arm_blockers"));
    assert!(!health_props.contains_key("rx_param_snapshot_frames"));

    let (tap_tx, mcap_rx) = tokio::sync::broadcast::channel::<TrunkTapEvent>(64);
    let live_rx = tap_tx.subscribe();
    let live = start_foxglove_live("127.0.0.1:0".parse().unwrap(), live_rx)
        .await
        .expect("start read-only foxglove server");
    let mut ws = foxglove_client(live.port()).await;

    let mut telem_ch_id = None;
    let mut snap_ch_id = None;
    let mut telem_validator = None;
    let mut snap_validator = None;
    let mut saw_server_info = false;

    while telem_ch_id.is_none() || snap_ch_id.is_none() || !saw_server_info {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("foxglove advertise timeout")
            .expect("ws open")
            .expect("ws frame");
        if let Message::Text(txt) = msg {
            let v: serde_json::Value = serde_json::from_str(&txt).unwrap();
            match v["op"].as_str() {
                Some("serverInfo") => {
                    let caps = v["capabilities"].as_array().unwrap();
                    assert!(
                        !caps.iter().any(|c| matches!(
                            c.as_str(),
                            Some("clientPublish" | "parameters" | "services")
                        )),
                        "Foxglove must stay read-only: {caps:?}"
                    );
                    saw_server_info = true;
                }
                Some("advertise") => {
                    for ch in v["channels"].as_array().unwrap() {
                        let topic = ch["topic"].as_str().unwrap();
                        let schema: serde_json::Value =
                            serde_json::from_str(ch["schema"].as_str().unwrap()).unwrap();
                        let compiled = jsonschema::validator_for(&schema).unwrap();
                        if topic == TOPIC_TELEMETRY {
                            telem_ch_id = Some(ch["id"].as_u64().unwrap());
                            telem_validator = Some(compiled);
                        } else if topic == TOPIC_PARAM_SNAPSHOT {
                            snap_ch_id = Some(ch["id"].as_u64().unwrap());
                            snap_validator = Some(compiled);
                        }
                    }
                }
                _ => {}
            }
        }
    }
    let telem_validator = telem_validator.unwrap();
    let snap_validator = snap_validator.unwrap();
    ws.send(Message::Text(
        serde_json::json!({
            "op": "subscribe",
            "subscriptions": [
                { "id": 1, "channelId": telem_ch_id.unwrap() },
                { "id": 2, "channelId": snap_ch_id.unwrap() }
            ]
        })
        .to_string()
        .into(),
    ))
    .await
    .expect("subscribe telemetry and param_snapshot");
    tokio::time::sleep(Duration::from_millis(30)).await;

    let recorder = McapRecorder::new(Cursor::new(Vec::new()), 1, 1_700_000_000_000_000_000, 0)
        .expect("new mcap recorder");
    let rec_handle = spawn_mcap_recorder(mcap_rx, recorder, |err| {
        panic!("unexpected mcap error: {err}")
    });

    // Emit Loaded snapshot, non-Loaded snapshot (values: None), and non-finite float fixture,
    // plus disarmed (non-zero arm_blockers) and armed (0 arm_blockers) telemetry.
    let loaded_vals = ParamSnapshotValues {
        gyro_bias_rad_s: [-0.01, 0.02, -0.03],
        accel_bias_m_s2: [0.1, -0.2, 0.3],
        accel_scale: [1.01, 0.99, 1.02],
        imu_rotation: 1,
        vehicle_domain: 1,
        actuator_pwm_hz: 50,
        rc_receiver_mode: 2,
        rc_policy: 0,
        trunk_baud: 0,
        gains: [
            0.50, 0.35, 0.45, 0.52, 2.0, 0.2, 0.15, 4.5, 0.15, 0.25, 6.0, 2.0, 0.3, 0.25, 1.5, 4.0,
            1.5, 0.35, 0.3, 0.2,
        ],
    };
    let snap_loaded = ParamSnapshot {
        session_nonce: 77,
        param_status: ParamLoadStatus::Loaded,
        generation: 5,
        values: Some(loaded_vals),
    };
    let snap_corrupt = ParamSnapshot {
        session_nonce: 77,
        param_status: ParamLoadStatus::CorruptUnrecovered,
        generation: 0,
        values: None,
    };
    let snap_non_finite = ParamSnapshot {
        session_nonce: 77,
        param_status: ParamLoadStatus::Loaded,
        generation: 6,
        values: Some(ParamSnapshotValues {
            gyro_bias_rad_s: [f32::NAN, 0.0, f32::INFINITY],
            ..loaded_vals
        }),
    };

    let mut t_blocked = telemetry(100_000, VehicleDomain::Rover);
    t_blocked.arm_blockers =
        bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW | bbwire::ARM_BLOCKER_RC_CLEAN_DISARM_PENDING;
    let mut t_armed = telemetry(104_000, VehicleDomain::Rover);
    t_armed.armed = true;
    t_armed.arm_blockers = 0;

    let _ = tap_tx.send(TrunkTapEvent::ParamSnapshot {
        rx_companion_us: 100_000,
        clock_offset_us: Some(1_000),
        snapshot: snap_loaded,
    });
    let _ = tap_tx.send(TrunkTapEvent::ParamSnapshot {
        rx_companion_us: 120_000,
        clock_offset_us: None,
        snapshot: snap_corrupt,
    });
    let _ = tap_tx.send(TrunkTapEvent::ParamSnapshot {
        rx_companion_us: 140_000,
        clock_offset_us: Some(1_000),
        snapshot: snap_non_finite,
    });
    let _ = tap_tx.send(TrunkTapEvent::Telemetry {
        rx_companion_us: 100_000,
        clock_offset_us: Some(1_000),
        telemetry: t_blocked,
    });
    let _ = tap_tx.send(TrunkTapEvent::Telemetry {
        rx_companion_us: 104_000,
        clock_offset_us: Some(1_000),
        telemetry: t_armed,
    });

    let mut fg_telem = Vec::new();
    let mut fg_snaps = Vec::new();
    while fg_telem.len() < 2 || fg_snaps.len() < 3 {
        let msg = tokio::time::timeout(Duration::from_secs(2), ws.next())
            .await
            .expect("foxglove message timeout")
            .expect("ws open")
            .expect("ws frame");
        if let Message::Binary(bin) = msg
            && bin.first() == Some(&1u8)
            && bin.len() > 13
        {
            let sub_id = u32::from_le_bytes(bin[1..5].try_into().unwrap());
            let json: serde_json::Value = serde_json::from_slice(&bin[13..]).unwrap();
            if sub_id == 1 {
                telem_validator
                    .validate(&json)
                    .expect("foxglove /mcu/telemetry schema");
                fg_telem.push(json);
            } else if sub_id == 2 {
                snap_validator
                    .validate(&json)
                    .expect("foxglove /mcu/param_snapshot schema");
                fg_snaps.push(json);
            }
        }
    }

    drop(tap_tx);
    let _ = ws.close(None).await;
    let _ = live.stop().await;
    let (cursor, rec_summary) = rec_handle.join().unwrap().unwrap();
    assert_eq!(rec_summary.dropped, 0);
    assert_eq!(rec_summary.messages, 5);

    // Independent MCAP reader validates every message against its embedded jsonschema.
    let rb = read_back(&cursor.into_inner());
    let mcap_telem = &rb.by_topic[TOPIC_TELEMETRY];
    let mcap_snaps = &rb.by_topic[TOPIC_PARAM_SNAPSHOT];
    assert_eq!(mcap_telem.len(), 2);
    assert_eq!(mcap_snaps.len(), 3);

    let expected_blocked = u64::from(
        bbwire::ARM_BLOCKER_RC_ARM_SWITCH_LOW | bbwire::ARM_BLOCKER_RC_CLEAN_DISARM_PENDING,
    );
    for (mcap_t, fg_t, exp_blockers) in [
        (&mcap_telem[0].2, &fg_telem[0], expected_blocked),
        (&mcap_telem[1].2, &fg_telem[1], 0u64),
    ] {
        assert_eq!(mcap_t["arm_blockers"].as_u64(), Some(exp_blockers));
        assert_eq!(fg_t["arm_blockers"].as_u64(), Some(exp_blockers));
    }

    // Verify log_time == publish_time == rx_companion_us * 1_000 on /mcu/param_snapshot.
    assert_eq!(mcap_snaps[0].0, 100_000_000);
    assert_eq!(mcap_snaps[0].1, 100_000_000);
    assert_eq!(mcap_snaps[1].0, 120_000_000);
    assert_eq!(mcap_snaps[1].1, 120_000_000);
    assert_eq!(mcap_snaps[2].0, 140_000_000);
    assert_eq!(mcap_snaps[2].1, 140_000_000);

    for (mcap_s, fg_s) in [
        (&mcap_snaps[0].2, &fg_snaps[0]),
        (&mcap_snaps[1].2, &fg_snaps[1]),
        (&mcap_snaps[2].2, &fg_snaps[2]),
    ] {
        assert_eq!(mcap_s, fg_s);
    }
    assert_eq!(mcap_snaps[0].2["session_nonce"].as_u64(), Some(77));
    assert_eq!(mcap_snaps[0].2["param_status"].as_str(), Some("Loaded"));
    assert_eq!(mcap_snaps[0].2["generation"].as_u64(), Some(5));
    assert_eq!(
        mcap_snaps[0].2["values"]["actuator_pwm_hz"].as_u64(),
        Some(50)
    );
    assert_eq!(
        mcap_snaps[1].2["param_status"].as_str(),
        Some("CorruptUnrecovered")
    );
    assert!(mcap_snaps[1].2["values"].is_null());
    assert!(mcap_snaps[2].2["values"]["gyro_bias_rad_s"][0].is_null());
    assert!(mcap_snaps[2].2["values"]["gyro_bias_rad_s"][2].is_null());
}

// spec: wire-link / Wire v8 read-only ParamSnapshot frame and McuTelemetry arm_blockers
// spec: sitl-physics / VirtualReflexNode active ParamBlock snapshot and arm_blockers emission
#[test]
fn wire_v8_reconfig_param_snapshot_never_pairs_stale_telemetry_across_poll_orders() {
    use bbcore::{COMPANION_TIMEOUT_US, RcPolicy};
    use bbnav::CompanionTrunkCore;
    use bbsim::{SitlConfig, VirtualReflexNode};
    use bbwire::{CompanionFrame, DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US, encode_companion_frame};

    // Exercise BOTH poll orders (polled at 504 ms vs skipped 504 ms poll) across both
    // Optional -> Required policy change and Rover -> Biped domain switch via the real
    // VirtualReflexNode -> CompanionTrunkCore::observe_state() wire path.
    for skip_504_poll in [false, true] {
        let mut node = VirtualReflexNode::with_physics_and_rc_policy(
            VehicleDomain::Rover,
            RcPolicy::Optional,
            SitlConfig::default(),
        );
        let mut core = CompanionTrunkCore::new(
            COMPANION_TIMEOUT_US,
            DEFAULT_MAX_RTT_US,
            DEFAULT_MAX_SLEW_US,
        );
        let mut cbuf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut tx = Vec::new();
        let mut seq = 1u32;

        for ms in 1..=504u64 {
            let now_us = ms * 1_000;
            if ms == 501 || ms == 502 {
                let mode = if ms == 501 {
                    CompanionMode::Disarmed
                } else {
                    CompanionMode::HoldPosition
                };
                let cmd = CompanionCommand {
                    seq,
                    mcu_session_nonce: node.wire_trunk().session_nonce(),
                    producer_mcu_us: now_us,
                    source_age_us: 0,
                    mode,
                };
                seq += 1;
                node.feed_companion_bytes(
                    now_us,
                    encode_companion_frame(&CompanionFrame::Command(cmd), &mut cbuf).unwrap(),
                );
            }
            let _ = node.step_1khz(now_us);
            if !(skip_504_poll && ms == 504) {
                tx.clear();
                node.poll_companion_tx(now_us, &mut tx);
                let _ = core.ingest_rx_bytes(now_us, &tx);
            }
        }

        // Pre-change baseline: Optional Rover snapshot paired with telemetry.
        let obs_pre = core.observe_state(504_000);
        assert_eq!(
            obs_pre.param_snapshot.unwrap().0.values.unwrap().rc_policy,
            RcPolicy::Optional.to_raw()
        );
        assert!(obs_pre.telemetry.is_some());
        if !skip_504_poll {
            assert_eq!(obs_pre.telemetry.unwrap().0.arm_blockers, 0);
        }

        // Switch to Required before 505 ms and poll at 505 ms.
        node.mux_mut().set_rc_policy(RcPolicy::Required);
        tx.clear();
        node.poll_companion_tx(505_000, &mut tx);
        let _ = core.ingest_rx_bytes(505_000, &tx);

        // Reading observe_state() between frames at 505 ms MUST see Required snapshot and MUST NOT
        // pair it with stale Optional telemetry (arm_blockers=0)!
        let obs_505 = core.observe_state(505_000);
        assert_eq!(
            obs_505.param_snapshot.unwrap().0.values.unwrap().rc_policy,
            RcPolicy::Required.to_raw(),
            "skip_504_poll={skip_504_poll}"
        );
        assert_eq!(
            obs_505.telemetry, None,
            "skip_504_poll={skip_504_poll}: stale pre-change telemetry must not pair with Required"
        );

        // Advance to first fresh post-change telemetry at 508 ms -> pairs with Required + RC_LINK_LOST.
        for ms in 505..=508u64 {
            let now_us = ms * 1_000;
            let _ = node.step_1khz(now_us);
            tx.clear();
            node.poll_companion_tx(now_us, &mut tx);
            let _ = core.ingest_rx_bytes(now_us, &tx);
        }
        let obs_508 = core.observe_state(508_000);
        assert_eq!(
            obs_508.param_snapshot.unwrap().0.values.unwrap().rc_policy,
            RcPolicy::Required.to_raw()
        );
        let (t_508, t_rx) = obs_508.telemetry.expect("508 ms fresh Required telemetry");
        assert_eq!(t_rx, 508_000);
        assert_eq!(t_508.domain, Some(VehicleDomain::Rover));
        assert_eq!(t_508.arm_blockers, bbwire::ARM_BLOCKER_RC_LINK_LOST);

        // Switch domain Rover -> Biped before 509 ms: between-frame observe_state at 509 ms
        // must NOT pair Biped snapshot with Rover telemetry, and 512 ms fresh Biped telemetry
        // must report RC_LINK_LOST | VEHICLE_NOT_STATIONARY (no legged supervisor).
        node.mux_mut().set_domain(VehicleDomain::Biped);
        tx.clear();
        node.poll_companion_tx(509_000, &mut tx);
        let _ = core.ingest_rx_bytes(509_000, &tx);
        let obs_509 = core.observe_state(509_000);
        assert_eq!(
            obs_509
                .param_snapshot
                .unwrap()
                .0
                .values
                .unwrap()
                .vehicle_domain,
            3
        );
        assert_eq!(obs_509.telemetry, None);

        for ms in 509..=512u64 {
            let now_us = ms * 1_000;
            let _ = node.step_1khz(now_us);
            tx.clear();
            node.poll_companion_tx(now_us, &mut tx);
            let _ = core.ingest_rx_bytes(now_us, &tx);
        }
        let obs_512 = core.observe_state(512_000);
        assert_eq!(
            obs_512
                .param_snapshot
                .unwrap()
                .0
                .values
                .unwrap()
                .vehicle_domain,
            3
        );
        let (t_512, _) = obs_512.telemetry.expect("512 ms fresh Biped telemetry");
        assert_eq!(t_512.domain, Some(VehicleDomain::Biped));
        assert_eq!(
            t_512.arm_blockers,
            bbwire::ARM_BLOCKER_RC_LINK_LOST | bbwire::ARM_BLOCKER_VEHICLE_NOT_STATIONARY
        );

        // Advance past 1 Hz periodic Hello resend (1_512 ms): unchanged refresh preserves telemetry!
        for ms in 513..=1_512u64 {
            let now_us = ms * 1_000;
            let _ = node.step_1khz(now_us);
            tx.clear();
            node.poll_companion_tx(now_us, &mut tx);
            let _ = core.ingest_rx_bytes(now_us, &tx);
        }
        let obs_1512 = core.observe_state(1_512_000);
        assert_eq!(
            obs_1512
                .param_snapshot
                .unwrap()
                .0
                .values
                .unwrap()
                .vehicle_domain,
            3
        );
        assert!(obs_1512.telemetry.is_some());
    }
}
