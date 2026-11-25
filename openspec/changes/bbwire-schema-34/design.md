# Design: `bbwire-schema-34`

Architect: `gemini` (`gemini-4-carbon`, `low`)

## Context

- `crates/bbwire/src/lib.rs:22-127` defines manual `WIRE_PROTOCOL_VERSION = 1`, positional `postcard` enums `VehicleDomain`, `CompanionMode` (`TeleopVelocity` and `AutonomousVelocity` share identical `(f32, f32, f32, f32)` layouts at `lib.rs:41-52`), `ControlAuthority`, and bidirectional `WireFrame`, wrapped in `WireEnvelope { version, seq, timestamp_us, frame }`.
- `crates/bbwire/src/frame.rs:10,40-97,107-171` uses `MAX_WIRE_FRAME_LEN = 256` for raw `postcard + CRC-32C` (`frame.rs:44`), COBS decode input (`frame.rs:77`), and `FrameDecoder` capacity (`frame.rs:107,161`), so `255..=256`-byte raw payloads encode (`257..=258` COBS bytes + `0x00`) and fail `decode_frame`/`FrameDecoder` with `FrameOverflow`. `decode_frame` checks `envelope.version` only **after** `postcard::take_from_bytes_crc32` (`frame.rs:85-94`), turning added variants in a newer build into `IntegrityOrDeserializeFailure`.
- `crates/bbwire/src/trunk.rs:80,185-217` refreshes `step.latest_heartbeat_mcu_us = Some(rx_mcu_us)` on **every** `Ok(env)`—including `WireFrame::McuTelemetry` and `WireFrame::Pong` (`trunk.rs:205-207`)—and folds `DecodeError::UnsupportedVersion` into `self.crc_error_count` (`trunk.rs:210-216`). The same echo bug appears in `crates/bbnav/src/soak.rs:218-222` and `crates/bbsim/src/fault_soak.rs:191-195`, while `crates/bbnav/src/trunk.rs:450-452,502-504` refreshes `last_rx_companion_us` on echoed `CompanionCommand`/`Ping`/`LinkStatus`.
- `git log -S` confirms neither `WireEnvelope.seq` (`lib.rs:112`) nor `CompanionCommand.seq` (`lib.rs:33`) is checked by any production receiver (`crates/bbcore/src/mux.rs:1343-1383`), and `WireFrame::LinkStatus` (`lib.rs:94-99,107`) has zero production senders (`trunk.rs:588` test only). `WireEnvelope.timestamp_us` mixes companion clock (`Ping`, `crates/bbnav/src/trunk.rs:326`), MCU clock (`Pong`/`McuTelemetry`, `crates/bbwire/src/trunk.rs:260,286`), and estimated MCU clock (`CompanionCommand`, `crates/bbnav/src/trunk.rs:425`; companion clock in `soak.rs:439` and `fault_soak.rs:524`).
- `crates/bbcore/src/mux.rs:1145-1233` already exposes `CommandMux::request_network_arm(rx_us, NetworkArmRequest)` (`#31`), and `crates/bbnav/src/mavlink.rs:2005` holds a `// shortcut:` awaiting `#34`'s wire `ArmRequest`.

## Goals / Non-Goals

**Goals:**
- Validate wire protocol version and schema identity **before** `postcard` deserialization (after CRC-32C verification) with dedicated mismatch counters (`modelled` in host tests, `compile-checked` on Cortex-M).
- Enforce link direction at the type/header boundary so echoed frames never refresh peer liveness on either MCU or companion, align raw vs COBS buffer capacities, pin golden bytes for every enum variant, and establish unambiguous sequence/timestamp rules.

**Non-Goals:**
- `#35` (`bbnav::trunk` producer-timestamp expiry for `HoldPosition`/`AutonomousVelocity`), cryptographic link authentication (covered by `#41`), or unifying `bbsim`/`bbnav` soak harnesses (`#47`).

## Decisions

### Decision 1: Pre-Deserialize Wire Header, Schema Hash & Buffer Sizing (`OPEN-Q-1`)
- **Option A: Prepend fixed 6-byte raw header `[version: u8, direction: u8, schema_hash_le: [u8; 4]]` ahead of `postcard` payload, all covered by trailing 4-byte `CRC-32C`, with `MAX_RAW_PAYLOAD_LEN = 244` (`MAX_UNSTUFFED_LEN = 254`, `MAX_COBS_BODY_LEN = 255`, `MAX_WIRE_FRAME_LEN = 256`).** `schema_hash` is a `const u32` `CRC-32C` computed at compile time over canonical schema descriptor strings (or `postcard::experimental::schema` if enabled) plus golden-byte tests on every enum variant. `decode_*` checks `CRC-32C` first, then `version` (`UnsupportedVersion`), `schema_hash` (`SchemaMismatch`), and `direction` (`WrongDirection`) **before** `postcard::from_bytes`, incrementing `schema_mismatch_count` instead of `crc_error_count`.
  - *Cost:* ~110 LOC in `crates/bbwire/src/{lib.rs,frame.rs,trunk.rs}` (`+5 B` wire overhead vs current `version: u8`).
  - *Blast radius:* `bbwire`, `bbnav`, `bbsim`, `bbpilot` (`UART7` TX buffer stays `256 + 1` bytes).
  - *Forecloses:* Silent `P2`/`P3` swap or miscounting schema drift as UART CRC noise even when an author forgets to bump `WIRE_PROTOCOL_VERSION`.
  - *Adopter seam:* Adding/reordering any `bbwire` field or enum variant must update the canonical schema input + golden-byte tests, changing `WIRE_SCHEMA_HASH` automatically; developers who forget to bump `WIRE_PROTOCOL_VERSION` still get deterministic `SchemaMismatch` rejection instead of `crc_error_count` or silent mis-parse.
- **Option B: Prepend 2-byte raw header `[version: u8, direction: u8]` ahead of `postcard` payload + trailing `CRC-32C`, relying on manual `WIRE_PROTOCOL_VERSION` bumps and golden-byte unit tests.**
  - *Cost:* ~75 LOC (`+1 B` wire overhead).
  - *Blast radius:* Same crates, 4 bytes smaller per frame.
  - *Forecloses:* Detecting an unbumped `WIRE_PROTOCOL_VERSION` drift on the wire as a schema mismatch when someone builds from a modified branch before golden tests are updated.
  - *Adopter seam:* Developers must bump `WIRE_PROTOCOL_VERSION` manually whenever wire types change; if they do nothing, `CRC-32C` passes and `postcard` either mis-maps same-sized variants or increments `crc_error_count`.

### Decision 2: Direction-Typed Frames, Sequence Numbers & Timestamp Clock Domains (`OPEN-Q-2`)
- **Option A: Split `WireFrame` into typed `CompanionFrame` (`Command`, `Ping`, `Hello`, `LinkStatus`) and `McuFrame` (`Telemetry`, `Pong`, `Hello`) with `encode_companion_frame`/`decode_companion_frame` and `encode_mcu_frame`/`decode_mcu_frame`; drop `WireEnvelope.{seq, timestamp_us}` so timestamps live only on frames with explicit domain names (`t1_companion_tx_us`, `estimated_mcu_us`, `uptime_mcu_us`), and enforce strictly advancing `CompanionCommand.seq` (`seq_is_newer`) in `McuTrunkEndpoint` (resetting on trunk session reset/companion `Hello` boot nonce).**
  - *Cost:* ~130 LOC across `bbwire`, `bbcore`, `bbnav`, `bbsim`, `bbpilot`.
  - *Blast radius:* Every `encode_frame`/`decode_frame`/`WireEnvelope` call site updates to directional types.
  - *Forecloses:* Accidentally matching or encoding the wrong direction at compile time, confusing companion vs MCU clock domains on an outer envelope, or applying a replayed/out-of-order `CompanionCommand`.
  - *Adopter seam:* MCU code calls `decode_companion_frame` / `encode_mcu_frame` and companion code calls `decode_mcu_frame` / `encode_companion_frame`; echoed self-frames fail with `DecodeError::WrongDirection` before `postcard` runs and never touch heartbeat timestamps.
- **Option B: Keep one `WireFrame` enum and `WireEnvelope { sender_tx_us: u64, frame }`, drop both `WireEnvelope.seq` and `CompanionCommand.seq`, and reject wrong-direction frames via `WireFrame::direction()` in `McuTrunkEndpoint` and `CompanionTrunkCore`.**
  - *Cost:* ~80 LOC across `bbwire`, `bbnav`, `bbsim`, `bbpilot`.
  - *Blast radius:* Smaller signature churn on `encode_frame`/`decode_frame`, plus a one-field `CompanionCommand` trim in `bbcore`/`bbcrsf` tests.
  - *Forecloses:* Compile-time prevention of constructing/handling wrong-direction variants and per-command replay/reorder rejection.
  - *Adopter seam:* Direct `decode_frame` callers must remember to check `frame.direction()`; callers doing nothing could still accept wrong-direction frames in custom harnesses.

### Decision 3: `Hello` Frame Cadence, Build ID & Unused `LinkStatus` (`OPEN-Q-3`)
- **Option A: Add `HelloFrame { wire_version: u8, schema_hash: u32, build_id: u64, session_nonce: u32, role_info: ... }` in both directions (sent on trunk startup and at `1 Hz` alongside `Ping`/telemetry), populate `build_id` from a deterministic 64-bit git/package fingerprint in `build.rs` (zero heap), and delete unused `WireFrame::LinkStatus` (folding link counters into `McuTelemetry` / `TrunkHealthSnapshot`).**
  - *Cost:* ~95 LOC across `bbwire` (`build.rs` + types), `bbnav::trunk`, and `bbpilot`.
  - *Blast radius:* `bbwire`, `bbnav`, `bbsim`, `bbpilot`.
  - *Forecloses:* Carrying dead `LinkStatus` variants on the wire; changing `session_nonce` cleanly resets `CompanionCommand.seq` tracking across companion restarts.
  - *Adopter seam:* Custom trunk peers send `Hello` on connect/`1 Hz` (or `Ping`/`Command` still works while `Hello` exposes peer `build_id` and resets sequence state on companion restart); callers doing nothing fail to compile if referencing removed `LinkStatus`.
- **Option B: Add `HelloFrame` (sent once on startup + on reconnect) while retaining `LinkStatus` in `CompanionToMcu`.**
  - *Cost:* ~75 LOC.
  - *Blast radius:* Preserves `LinkStatus` test sites in `trunk.rs`/`soak.rs`/`fault_soak.rs`.
  - *Forecloses:* Trimming an unproduced wire variant now, and a single dropped startup `Hello` requires periodic retry logic anyway.
  - *Adopter seam:* Existing `LinkStatus` references compile, while `Hello` diagnostics remain optional until received.

### Decision 4: Scope Boundary for `#31` One-Shot `ArmRequest` Wire Variant (`OPEN-Q-4`)
- **Option A: Keep `#34` strictly scoped to wire schema/direction/hello/echo hardening; leave `ArmRequest` + `bbnav::mavlink` `ARM_DISARM` wiring to a dedicated follow-up slice immediately after `#34`.**
  - *Cost:* `0` extra LOC in `bbcore`/`bbpilot`/`bbnav::mavlink`.
  - *Blast radius:* Keeps `#34` focused on `bbwire` and trunk endpoints without mixing arming-path state changes into the framing overhaul.
  - *Forecloses:* Closing the `mavlink.rs:2005` `ARM_DISARM` shortcut in this PR (requires one clean `WIRE_PROTOCOL_VERSION` bump in the follow-up).
  - *Adopter seam:* `CommandMux::request_network_arm` stays ready in `bbcore`; headless vehicles remain safely disarmed over the trunk until the `ArmRequest` slice lands.
- **Option B: Include `ArmRequest { seq: u32, estimated_mcu_us: u64 }` in `CompanionFrame` now and wire `McuTrunkEndpoint` -> `bbpilot` -> `CommandMux::request_network_arm` (leaving `mavlink.rs` `ARM_DISARM` policy to its own PR).**
  - *Cost:* ~65 extra LOC across `bbwire`, `bbpilot/src/{trunk.rs,main.rs}`, and tests.
  - *Blast radius:* Touches `firmware/bbpilot/src/main.rs` arming input plumbing in the same PR as wire framing.
  - *Forecloses:* Keeping `#34` purely transport/schema-scoped.
  - *Adopter seam:* `bbnav` gains the wire frame needed for headless arming without a second `bbwire` bump, while `RcPolicy::Required` vehicles still reject all network arm requests.

## Risks / Trade-offs

- **[Risk] Echoed wrong-direction frames inflating `crc_error_count`** -> Mitigation: Track `wrong_direction_count` and `schema_mismatch_count` distinctly from `crc_error_count` (exposing mismatch health in `McuTelemetry` / `TrunkHealthSnapshot`) so bench operators immediately distinguish tty echo, version skew, and electrical noise.
- **[Risk] Companion restart resetting `CompanionCommand.seq` to `1` while MCU stays powered** -> Mitigation: Under Decision 2A + 3A, a new companion `HelloFrame.session_nonce` (or `> 200 ms` companion timeout expiry) resets the MCU's `last_cmd_seq` window cleanly without accepting same-session replays.

## Migration Plan

1. Obtain owner rulings on `OPEN-Q-1..4` and `Approved-by:` `sha256` digest in `proposal.md`.
2. Implement header/direction/schema framing, golden-byte variant suite, `Hello` handshake, and echo-safe trunk endpoints in `crates/bbwire`, then update `bbnav`, `bbsim`, `bbcore`/`bbcrsf` test call sites, and `firmware/bbpilot`.
3. Run scoped `cargo mutants -p bbwire` (`0` survivors), archive `bbwire-schema-34`, and pass `task verify`.

## Open Questions

- **OPEN-Q-1 (Needs Owner Ruling — Decision 1 Pre-Deserialize Header & Schema Hash):** Choose **Option A** (6-byte `[version, direction, schema_hash_le]` header + dedicated mismatch counter + aligned `244 B` raw / `256 B` COBS bounds) or **Option B** (2-byte `[version, direction]` header relying on manual version bumps + golden tests)?
- **OPEN-Q-2 (Needs Owner Ruling — Decision 2 Direction Types, Sequences & Timestamps):** Choose **Option A** (separate `CompanionFrame` / `McuFrame` types, drop outer `WireEnvelope.{seq, timestamp_us}` in favor of explicit domain-named frame timestamps, and check `CompanionCommand.seq` on MCU) or **Option B** (single `WireFrame` with runtime direction check and drop both sequence fields)?
- **OPEN-Q-3 (Needs Owner Ruling — Decision 3 `Hello` Handshake & `LinkStatus`):** Choose **Option A** (`1 Hz` + startup bidirectional `HelloFrame` with `build_id` + `session_nonce`, and remove unused `LinkStatus`) or **Option B** (startup `HelloFrame` while keeping `LinkStatus`)?
- **OPEN-Q-4 (Needs Owner Ruling — Decision 4 `ArmRequest` Inclusion):** Choose **Option A** (keep `#34` strictly scoped to wire schema/direction/hello/echo; `ArmRequest` in follow-up) or **Option B** (include `ArmRequest` wire variant + `bbpilot` forwarding in `#34`)?
