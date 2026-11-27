# Design: `telemetry-mcap-25`

Architect: `claude` (`opus`, `high`)

## Context

Opened this session (`git log -S 'foxglove' -- crates/` is empty; `git log -S 'mcap' -- crates/` finds only the doc comment at `crates/bbsim/src/physics.rs:204`, so no recorder code exists):
- `crates/bbnav/src/main.rs:72-121`: subcommands are `soak` and `trunk` only; `trunk` prints one summary line (`:39-63`). `crates/bbnav/Cargo.toml:9-13`: deps are `bbcore`, `bbwire`, `tokio`, `tokio-serial` — no `serde_json`, `mcap`, WebSocket, or `bbsim`.
- `crates/bbnav/src/trunk.rs:1121,1181`: decoded `McuTelemetry` goes into a `watch` channel (latest value; a slow reader silently misses frames). `:1015-1018` exposes it as `telemetry_receiver()`. `:3666-3667`: a held `watch` borrow blocks the reader task inside `telemetry_tx.send`, so a recorder that holds a borrow can stall the trunk.
- `crates/bbnav/src/trunk.rs:1146`: receive time is `elapsed_us(boot)` (companion monotonic, `:1067,1106`). `:218-250` `TrunkHealthSnapshot` carries `clock_locked`, `offset_us`, `last_rtt_us`, `peer_build_id`.
- `crates/bbwire/src/lib.rs:108-215`: `CompanionCommand` (`:117`), `McuTelemetry` (`:163`, `uptime_us` is MCU clock), `ImuTelemetry` (`:151`) derive `serde` only; `bbwire` is `no_std` (`Cargo.toml` workspace `serde` has `default-features = false`).
- `crates/bbnav/src/mavlink.rs:1457-1460`: `MavlinkEdgeAdapter` owns `system_id`, but no UDP runner exists yet; `:135` names `127.0.0.1:14550` for `SitlLocal`. The runner is #24 (open, blocked on #41/#71).
- `crates/bbsim/src/physics.rs:239-247`: ground-truth `VehicleState` (pose, velocity, rates) exists only inside `bbsim`; `bbnav` cannot see it.
- `crates/bbnav/src/trunk.rs:2270-2297`: tests already run the trunk over `tokio::io::duplex` against a real `McuTrunkEndpoint` peer; the integration test can reuse this without #24.
- `.agents/rules/safety-path.md:3`: `crates/bbnav/src/trunk.rs` is a safety-path file.
- Crates checked with `cargo info`: `mcap` 0.26.0 (MIT; default features `zstd`, `lz4`), `foxglove` 0.31.0 (MIT; WebSocket server + MCAP sink; defaults include `aws-lc-rs`, rust-version 1.88; toolchain is 1.100).

## Goals / Non-Goals

- **Goals:** an opt-in `.mcap` recorder of MCU telemetry, sent commands and link health whose channels decode from the file alone (bbops#59); a read-only Foxglove live view; neither can delay trunk `Ping`/`Command` ticks; stated clocks and vehicle identity.
- **Non-Goals:** SITL ground-truth channel (lands with #24); a web UI (bbops owns it); MAVLink UDP runner (#24); recording rotation/retention policy.

## Decisions

### Decision 1 (`OPEN-Q-1`): Message encoding per channel
- **Option A (Recommended): JSON messages, `jsonschema` schema records, from `bbnav`-owned record types** (`#[derive(Serialize, JsonSchema)]` mirrors of the `bbwire` structs, mapped by `From`). *Cost:* `serde_json` + `schemars`, ~150 LoC. *Size:* ~350 B/`McuTelemetry` → ~350 KB/s at 1 kHz before chunk compression. *Blast radius:* `bbnav` only; `bbwire` stays `no_std` and untouched. *Forecloses:* nothing; a recorded schema can version independently of the wire.
- **Option B: Protobuf with an embedded `FileDescriptorSet`** (Foxglove SDK derive or `prost`). *Cost:* derive/proto definitions plus a descriptor build step; ~5x smaller. *Forecloses:* trivial `jq`-style inspection; bbops (Go/TS) needs a protobuf runtime.
- **Option C: raw `postcard`.** Smallest, but not self-describing; rejected by bbops#59.
- **Adopter seam:** a reader needs only the file; the schema name is the channel's record type. Doing nothing (C) forces every reader to mirror `bbwire` at the same commit.

### Decision 2 (`OPEN-Q-2`): Library for file and live server
- **Option A (Recommended): `foxglove` SDK with `default-features = false`, features `websocket` + `zstd`** for both the MCAP sink and the WebSocket server; server advertises no client-publish, parameters or services. *Cost:* one dependency; larger tree (`tokio-tungstenite`). *Forecloses:* owning the ws-protocol; SDK is 0.x and may churn.
- **Option B: `mcap` crate + hand-written Foxglove ws-protocol server on `tokio-tungstenite`.** *Cost:* ~400 LoC of protocol code and tests we own. *Forecloses:* nothing; most control.
- **Option C: `mcap` only now; live server split to a follow-up issue.** *Cost:* smallest. *Forecloses:* M0.4's live-plot goal in this change.
- **Adopter seam:** the SDK's `log` writes to sinks synchronously, so under any option the trunk never calls it: a recorder task consumes Decision 3's tap. Default bind is `127.0.0.1:8765`; a non-loopback bind is telemetry-only, consistent with the #41 ruling.

### Decision 3 (`OPEN-Q-3`): Where telemetry leaves the trunk (safety-path file)
- **Option A (Recommended): opt-in `tokio::sync::broadcast` tap** passed into `spawn_companion_trunk_io`; the reader publishes `McuTelemetry` + health and the writer publishes each sent `CompanionCommand` with a synchronous `send` that never awaits. A lagging consumer receives `Lagged(n)`: oldest samples dropped, count exact, written to a `/bbnav/recorder_drops` channel. No tap attached → today's behaviour byte-for-byte. *Cost:* ~40 LoC in `trunk.rs`. *Physical outcome:* none; commands go out on schedule whether the recorder keeps up, stalls, or dies.
- **Option B: subscribe to the existing `watch` receivers.** *Cost:* zero trunk change. *Forecloses:* exact counts (losses invisible) and sent-command recording; a held borrow can stall the reader (`trunk.rs:3666`).
- **Option C: per-consumer `mpsc::try_send` (drop newest).** Same safety, two senders, keeps stale data and loses the newest under overload, which is worse for a live view.
- **Adopter seam:** callers that pass no tap see no change; capacity is a constructor argument.

### Decision 4 (`OPEN-Q-4`): Clock semantics
- **Option A (Recommended):** `log_time` = companion monotonic receive (or send) time in ns since trunk boot; `publish_time` = MCU `uptime_us` mapped onto the companion clock with the current `ClockSync` offset when locked, else equal to `log_time`; raw `uptime_us` and `clock_locked` stay in the payload; a `clock` metadata record pairs wall-clock UNIX ns with companion monotonic at recorder start. *Forecloses:* nothing; readers align to GCS wall-clock via the anchor.
- **Option B: `log_time` = MCU-aligned time.** Non-monotonic when the offset re-estimates or the MCU reboots (uptime resets).
- **Option C: `log_time` = wall clock.** Steps under NTP; breaks ordering.

### Decision 5 (`OPEN-Q-5`): Vehicle identity
- **Option A (Recommended):** `--sysid 1..=255` (default `1`) plus first-seen `domain`, `peer_build_id`, `WIRE_SCHEMA_HASH`, and `bbnav` version in a `vehicle` metadata record written at close. #24 passes the same value it gives `MavlinkEdgeAdapter`.
- **Option B:** omit `sysid` until #24 wires one. Files recorded before then cannot be tied to a bbops vehicle.

### Decision 6 (`OPEN-Q-6`): Scope and CLI
- **Option A (Recommended):** flags on `bbnav trunk`, all off by default; ground truth deferred to #24 with a `// shortcut:` at the channel table. The integration test drives a `duplex` trunk against `McuTrunkEndpoint` over `Quadcopter`/`Rover`/`SurfaceBoat` domains with a blackout.
- **Option B:** add `bbsim` as a `bbnav` dependency now for a ground-truth channel; duplicates #24's coupling.

## Risks / Trade-offs

- **[Unfinalized file on `kill -9`/power loss]** No MCAP summary/footer → chunks still readable by `mcap recover`; chunk size bounds the loss window. Clean shutdown finalizes.
- **[Disk full / write error]** Recorder logs once and stops; trunk unaffected (Decision 3 A).
- **[`zstd` is C (`zstd-sys`)]** Needs a C compiler for the CM5 target; uncompressed fallback if cross-build fails.
- **[SDK backpressure]** I have not confirmed the SDK's per-client queue policy; the slow-client test checks the trunk side regardless.

## Migration Plan

1. Tap in `trunk.rs`; 2. `mcap_log.rs` recorder + metadata; 3. live server; 4. CLI; 5. integration test, mutants, notices, archive.

## Open Questions

- `OPEN-Q-1`..`OPEN-Q-6` above each need an owner ruling (recommendations marked).
- Owner: is 1 kHz telemetry expected now, or 250 Hz as `trunk.rs:1013` documents? It sets the tap capacity and file size.
