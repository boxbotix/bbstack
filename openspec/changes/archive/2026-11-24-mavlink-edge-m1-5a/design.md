# Design: `mavlink-edge-m1-5a`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `Cargo.toml:22-33` and `crates/bbnav/{Cargo.toml:9-17,src/lib.rs:3-29,src/main.rs:61-110}` depend only on `bbcore`, `bbwire`, `tokio`, and `tokio-serial`, keeping `bbcore`, `bbwire`, `bbcrsf`, and `firmware/bbpilot` free of MAVLink.
- `crates/bbwire/src/lib.rs:24-116` defines `VehicleDomain`, `CompanionCommand`, `CompanionMode` (`Disarmed`, `TeleopVelocity`, `AutonomousVelocity`, `HoldPosition`), `ControlAuthority`, and `McuTelemetry` (which carries no airborne bit or separate one-shot arm/disarm frame yet; those belong to Epic `#30` `#31`–`#34`).
- `crates/bbcore/src/mux.rs:445-563` caches `last_companion_cmd` across `DirectCrsfOverride` (`P1`), defaults `None`/stale companion commands to `McuFailsafe` (`HoldPosition`, preserving `self.armed`), and unconditionally clears `self.armed = false` whenever a fresh `CompanionMode::Disarmed` executes (`mux.rs:551`).
- `crates/bbnav/src/trunk.rs:50-61,187-207,394-430,454-505` refreshes `CompanionMode::{Disarmed, HoldPosition, AutonomousVelocity}` timestamps to `now_mcu_us` on every send (`trunk.rs:413-415`) and keeps `LinkHealthState::Healthy` alive on `Pong` frames even when `latest_telemetry` stops updating (`trunk.rs:451,499`).
- `crates/bbsim/src/physics.rs:205-248` defines `Wgs84Pose` and `VehicleState`; `docs/ARCHITECTURE.md:99-106` and `#31`/`#32`/`#41` record the standing RC-loss, one-shot companion arming, ground-only hard disarm, and unsigned network-bind rulings; `PROVENANCE.md:7-30` and `THIRD_PARTY_NOTICES:60-81` govern MIT `mavlink/mavlink` attribution.

## Goals / Non-Goals

**Goals:**
- Deliver a deterministic, sans-I/O `MavlinkEdgeAdapter` in `crates/bbnav/src/mavlink.rs` matching `boxbotix/bbops` (`internal/mavcodec`) bit-for-bit on `0xB1` `HEARTBEAT.custom_mode` and the 9 `minimal.xml`/`common.xml` v2 messages (`#0, #1, #31, #32, #33, #76, #77, #84, #253`).
- Guarantee trunk command safety across companion restarts, RC override (`P1`) handovers, pong-only trunk stalls, and unsigned network UDP binds (`#41`) before `#31`–`#34` and `#24` consume the adapter.

**Non-Goals:**
- Async Tokio UDP socket I/O (`#24` `M1.5b`), `bbwire`/`bbcore` arm-request or P4 airborne-descent changes (`#31`–`#34`), MAVLink v1 (`0xFE`), `#70 RC_CHANNELS_OVERRIDE`, `PARAM_*`, `MISSION_*`, or packet signing.

## Decisions

### Decision 1: MAVLink v2 (`0xFD`) `common.xml` Framing Implementation (`OPEN-Q-1`)
- **Option A: Self-contained zero-new-dependency MAVLink v2 (`0xFD`, zero-trimmed payload, X.25 `CRC-16/MCRF4XX` + `CRC_EXTRA`, boundary-verified `MavlinkStreamParser`) codec in `crates/bbnav/src/mavlink.rs` with MIT `mavlink/mavlink` attribution in `THIRD_PARTY_NOTICES`.**
  - *Cost:* Self-contained codec in `crates/bbnav/src/mavlink.rs`; `0` new external crates or build scripts.
  - *Blast radius:* `crates/bbnav/src/{lib.rs,mavlink.rs}` and `THIRD_PARTY_NOTICES` (`Cargo.toml`/`Cargo.lock` untouched).
  - *Forecloses:* Decoding out-of-contract `common.xml` IDs without explicitly adding their layout and `CRC_EXTRA`.
  - *Adopter seam:* `bbops` (`gomavlib` `dialects/common`) interoperates bit-for-bit; callers doing nothing get fail-closed `UnsupportedMessageId` rejection on `#70`/`PARAM_*`/`MISSION_*` and byte-by-byte `0xFD` resync on unverified headers/CRCs.
- **Option B: External `mavlink` crate (`features = ["common", "mav2"]`) in `Cargo.toml` and `crates/bbnav/Cargo.toml`.**
  - *Cost:* ~250-message XML `build.rs` codegen + `Cargo.lock` growth.
  - *Blast radius:* `Cargo.toml`, `Cargo.lock`, `crates/bbnav/Cargo.toml`, `crates/bbnav/src/{lib.rs,mavlink.rs}`, `THIRD_PARTY_NOTICES`.
  - *Forecloses:* Zero-new-dependency host builds in `bbnav`.
  - *Adopter seam:* Callers see generated `common` types, though `MavlinkEdgeAdapter` still drops IDs outside the 9-message contract.

### Decision 2: Trunk Command Streaming State & Arm/Disarm Execution Safety Before `#31`–`#34` (`OPEN-Q-2`, `OPEN-Q-4`)
- **Option A: Represent "no command staged" as `Option<CompanionMode> = None` on `current_companion_mode(&mut self, now_us)` (never initializing to `Disarmed`); accept `NAV_LOITER_UNLIM (17) -> HoldPosition` and `DO_SET_MODE (176)` active modes (`1..=3` or `f32`-exact `0xB1xx_xx00` domain-matched words, rejecting `Disarmed`); and deny both `ARM_DISARM(1.0)` and `ARM_DISARM(0.0)` with `MAV_RESULT_DENIED` (emitting zero `CompanionMode::Disarmed` over `bbwire`) until `#31`–`#34` add the one-shot `ArmRequest` and MCU execution-time ground/P4-descent enforcement.**
  - *Cost:* ~25 LOC changing `staged_mode` to `Option<CompanionMode>` and denying `ARM_DISARM` until `#31`–`#34`.
  - *Blast radius:* `crates/bbnav/src/mavlink.rs` command translator and `current_companion_mode` caller signature for `#24`.
  - *Forecloses:* Companion-initiated MAVLink disarm during the brief window before Epic `#30` (`#31`–`#34`, sequenced before `#24`) lands MCU ground-only disarm enforcement.
  - *Adopter seam:* Trunk loops send `encode_companion_command` **only** when `current_companion_mode` returns `Some(mode)`; if a caller starts `bbnav` mid-flight and does nothing, `None` sends zero `CompanionCommand` frames so an RC override handover falls back to `McuFailsafe` (`HoldPosition`, motors kept running) instead of cutting propulsion.
- **Option B: Same `Option<CompanionMode> = None` startup and `ARM_DISARM(1.0)` / `DO_SET_MODE(Disarmed)` denial, but allow `ARM_DISARM(0.0, 0.0)` to emit a single non-retained `CompanionMode::Disarmed` in `InboundOutcome.command` (resetting `staged_mode = None`) only when fresh (`<= 200 ms`) `GroundContact::OnGround` telemetry shows `armed == true` and `active_authority` in `{CompanionTeleop, CompanionAutonomous}`.**
  - *Cost:* ~45 LOC tracking one-shot disarm eligibility and clearing `staged_mode`.
  - *Blast radius:* `crates/bbnav/src/mavlink.rs` inbound `#76` handler and `EdgeStateInput`.
  - *Forecloses:* Eliminating the sub-`200 ms` trunk-transit race where the vehicle enters `P1`/lifts off between companion ground check and `mux.rs:551` execution before `#32`–`#34` land.
  - *Adopter seam:* Callers must send `InboundOutcome.command` at most once and never cache `Disarmed`; if a caller re-sends the last `InboundOutcome.command` on a timer, `trunk.rs:413` would refresh `Disarmed` and cut motors on later handover.

### Decision 3: Explicit Sample Receipt Timestamps, `GroundContact`, & Pose Gating (`OPEN-Q-3`)
- **Option A: Carry explicit companion receipt timestamp `telemetry_rx_us: u64` and `GroundContact::{Unknown, OnGround { observed_us }, Airborne { observed_us }}` on `EdgeStateInput` (never stamping `poll_outbound`'s `now_us` onto cached attitude/ground state, and clearing caches when `!companion_trunk_healthy` or `observed_us > now_us`), while gating `#32` and `#33` emission on `Some(...)` finite pose samples.**
  - *Cost:* ~30 LOC for `GroundContact` + receipt-time freshness checks (`now_us - telemetry_rx_us <= 200_000 us`).
  - *Blast radius:* `crates/bbnav/src/{lib.rs,mavlink.rs}` `EdgeStateInput` struct fields.
  - *Forecloses:* Callers omitting observation timestamps or emitting `(0, 0)` Null-Island poses before EKF/GNSS lock.
  - *Adopter seam:* Callers pass the monotonic `rx_companion_us` captured when `McuTelemetry` actually arrived (`trunk.rs:499`); if pongs keep the trunk healthy while telemetry stalls and the caller keeps polling the same `EdgeStateInput`, `telemetry_rx_us` ages past `200 ms` and `BODY_NED` `#84` fails closed instead of rotating with an old heading.
- **Option B: Infer telemetry freshness inside `poll_outbound` from `McuTelemetry.uptime_us` deltas only and always emit zero-filled `#32`/`#33` on schedule.**
  - *Cost:* ~15 LOC in `poll_outbound`.
  - *Blast radius:* `crates/bbnav/src/mavlink.rs` and downstream `bbops#6` COP sentinel handling.
  - *Forecloses:* Detecting an already-stale first snapshot on adapter startup or distinguishing missing GNSS from `(0°N, 0°E)`.
  - *Adopter seam:* Callers passing a stale snapshot on the very first poll get `200 ms` of false freshness, and bench runs without GNSS overwrite `bbops` sentinels with `(0, 0)`.

### Decision 4: Unsigned Network Bind Ingress Policy (`OPEN-Q-5`, `#41` Reconciliation)
- **Option A: Require `EdgeIngress::{LoopbackTrusted, UntrustedNetworkTelemetryOnly}` on `MavlinkEdgeAdapter`; on `UntrustedNetworkTelemetryOnly` (any unsigned non-loopback UDP bind), emit outbound telemetry only and reject every inbound `#76 COMMAND_LONG` (`MAV_RESULT_DENIED`), `#84` setpoint, and unsigned `#0` GCS liveness update until MAVLink v2 message signing lands (`#41` ruling `7130700842`, superseding the peer-allowlist clause in `7131414802`).**
  - *Cost:* ~25 LOC enum + top-of-`handle_inbound_frame` gate.
  - *Blast radius:* `crates/bbnav/src/{lib.rs,mavlink.rs}` constructor/accessor and `#41` issue comment record.
  - *Forecloses:* Unauthenticated plain-IP command or teleop control without `bblink` or MAVLink v2 signing.
  - *Adopter seam:* `#24` maps `127.0.0.1` binds to `LoopbackTrusted` and explicit non-loopback binds to `UntrustedNetworkTelemetryOnly`; if an operator binds `0.0.0.0:14550` on a LAN, peers can view telemetry in QGC/`bbops` while forged commands/stops cannot move or disarm the vehicle.
- **Option B: Accept `#84` setpoints and non-arm `#76` mode switches on unsigned non-loopback binds, denying only `ARM_DISARM(1.0)` outside `SitlLocal` unless an operator peer-allowlist override is set (`7131414802`).**
  - *Cost:* ~20 LOC arm-only check.
  - *Blast radius:* `crates/bbnav/src/mavlink.rs` `#76` `ARM_DISARM` branch.
  - *Forecloses:* Protecting armed vehicles on a non-loopback debug bind from unauthenticated mode switches or velocity injection prior to signing.
  - *Adopter seam:* Any LAN host reaching an explicit non-loopback bind could inject `#84` velocity setpoints or `HoldPosition` without cryptographic signing.

## Risks / Trade-offs

- **[Risk] Outbound `0xB1` `HEARTBEAT.custom_mode` needs a `CompanionModeKind` nibble (`0..=3`) when `staged_mode` is `None`** -> Mitigation: Encode `CompanionModeKind::Disarmed (0)` when `!input.telemetry.armed` and `CompanionModeKind::HoldPosition (3)` when armed with `staged_mode == None`, while `current_companion_mode()` itself returns `None` so no `CompanionMode::Disarmed` wire frame is ever sent.
- **[Risk] Stale `#84` setpoints across GCS silence** -> Mitigation: Clamp `Some(TeleopVelocity)` to zero (`teleop_deadman_clamped = true` + instant `#0`/`#253` burst) once `now_us - last_teleop_rx_us > 300_000 us`.

## Migration Plan

1. Record owner approval (`Approved-by:` digest) resolving `OPEN-Q-4` and `OPEN-Q-5` (carrying forward Option A on `OPEN-Q-1..3`), and post a brief reconciling note on `#41`.
2. Update `crates/bbnav/src/{lib.rs,mavlink.rs}` for `Option<CompanionMode>`, `telemetry_rx_us` + `GroundContact`, `EdgeIngress`, and `CommandMux` + `TrunkSession` handover/stall tests.
3. Run scoped `cargo mutants` (`0` survivors), archive `mavlink-edge-m1-5a`, pass `task verify`, and request Codex re-review on PR `#29`.

## Open Questions

- **OPEN-Q-1..3 (Carried Forward — Option A previously approved):** Confirm keeping **Option A** on Decision 1 (zero-dep v2 codec), Decision 2 (`DO_SET_MODE` bare `1..=3` + exact `0xB1xx_xx00` active modes), and Decision 3 (`telemetry_rx_us` + `GroundContact` + `Some(...)` pose gating).
- **OPEN-Q-4 (Needs Owner Ruling — Decision 2 Disarm Before `#31`–`#34`):** Approve **Option A** (`current_companion_mode -> Option<CompanionMode>` starting at `None`, and deny **both** `ARM_DISARM(1.0)` and `ARM_DISARM(0.0)` until Epic `#30` `#31`–`#34` lands MCU-enforced ground disarm / airborne P4 descent) or **Option B** (emit one-shot non-retained `CompanionMode::Disarmed` when fresh `OnGround` telemetry shows companion already holds authority)?
- **OPEN-Q-5 (Needs Owner Ruling — Decision 4 `#41` Reconciliation):** Approve **Option A** (`EdgeIngress::UntrustedNetworkTelemetryOnly` rejects **all** inbound `#76` commands, `#84` setpoints, and unsigned `#0` liveness on non-loopback binds until MAVLink v2 signing lands, matching `#41` `7130700842`) or **Option B** (deny only `ARM_DISARM` on non-loopback binds with peer-allowlist override)?
