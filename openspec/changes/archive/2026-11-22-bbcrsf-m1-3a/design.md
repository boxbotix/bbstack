# Design: `bbcrsf-m1-3a`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `crates/bbcrsf/Cargo.toml:1-7` declares zero dependencies; `crates/bbcrsf/src/lib.rs:1-5` enforces `#![no_std]` + `#![forbid(unsafe_code)]` and defines only `CRSF_BAUDRATE = 420_000` and `CRSF_MAX_PACKET_LEN = 64`.
- `Cargo.toml:28` already locks `crc = { version = "3.4", default-features = false }`, providing `crc::CRC_8_DVB_S2` (`poly = 0xD5`) in `#![no_std]` without porting lookup tables.
- `crates/bbcore/src/lib.rs:8-60` defines `CRSF_TIMEOUT_US = 150_000`, `TELEOP_DEADMAN_US = 300_000`, `COMPANION_TIMEOUT_US = 200_000`, and stateless `arbitrate_authority`. Lines `40-53` guard on `age_us <= COMPANION_TIMEOUT_US` (`200_000`), making the `age_us > TELEOP_DEADMAN_US` (`300_000`) zero-velocity deadman branch (`lines 45-53`) unreachable since `e8d3f55` (`git log -S 'TELEOP_DEADMAN_US'`).
- `docs/ARCHITECTURE.md:28,69-74,102-103` specifies a 420k CRSF link feeding a 1 kHz 4-state `CommandMux` (`P1` CRSF Override, `P2` Companion Teleop w/ 300 ms deadman, `P3` Companion Autonomous, `P4` MCU Failsafe) plus return telemetry (`BATTERY_SENSOR`, `GPS`, `FLIGHT_MODE`).
- `PROVENANCE.md:17,28` places `BossHobby/QUICKSILVER` lookup tables on the Tier-2 `git blame` watchlist and prefers first-principles derivation from open protocol specs.

## Goals / Non-Goals

**Goals:**
- Zero-heap (`alloc`-free), `#![forbid(unsafe_code)]` CRSF streaming parser and return telemetry encoders over caller-provided buffers.
- Stateful 1 kHz `CommandMux` enforcing pre-arm switch + idle-throttle latching, exact microsecond timeout boundaries (`150 ms` CRSF, `200 ms` companion link, `300 ms` mesh teleop deadman), and observable transition counters.

**Non-Goals:**
- Physical `bbpilot` `UART4` (`PA0`/`PA1`) DMA wiring (remains on #8 until Pixracer bench hardware is connected).
- EdgeTX JR-bay ground Reticulum CRSF ingest (`docs/ROADMAP.md:43`, Phase 4 `M4.1`).

## Decisions

### Decision 1: CRSF Stream Framing, CRC-8 & Sliding Resynchronization (`bbcrsf`)
- **Option A (Chosen): Fixed 64-byte sliding ring buffer (`CrsfParser`) validating sync/address (`0x00` broadcast, `0xC8`, `0xEA`, `0xEC`, `0xEE`), `len` in `2..=62`, and `crc::CRC_8_DVB_S2` over the full declared `[type, payload..]`, decoding known payload prefixes for forward-compatible extension bytes and advancing by 1 byte on CRC failure.**
  - *Cost:* Up to 63-byte shift/ring re-scan on corrupted sync bytes (~1 µs at 168 MHz Cortex-M4F).
  - *Blast radius:* Contained in `crates/bbcrsf`.
  - *Forecloses:* Custom vendor packets > 64 total bytes (outside CRSF spec).
  - *Adopter seam:* Callers feed raw UART bytes via `parser.push_byte(b)` (and `parser.poll()`). General-call (`0x00`) and standard device-addressed frames, as well as frames carrying future CRSF extension bytes inside their CRC-verified length, decode identically while short payloads and bytes outside `frame_length + 2` are rejected; if mid-stream noise contains a fake sync byte before a real frame, 1-byte sliding resync recovers the valid frame.
- **Option B: Flush the entire accumulation buffer on CRC mismatch or copy a 256-entry CRC8 table from `QUICKSILVER`.**
  - *Cost:* Buffer flush drops a valid frame whenever preceding garbage happened to contain `0xC8`; copying a lookup table triggers Tier-2 `git blame` provenance auditing (`PROVENANCE.md:17`).
  - *Blast radius:* Slower RC override recovery (< 2 ms budget) under UART line glitches.
  - *Forecloses:* Zero-notice pure first-principles provenance.

### Decision 2: 16x 11-Bit Channel Unpacking & Normalization (`bbcrsf`)
- **Option A (Recommended): Exact 22-byte little-endian bitfield unpack/pack (`[u16; 16]`, `0..=2047`) plus clamped `f32` helpers (`ticks_to_bipolar` -> `[-1.0, 1.0]` around `992`, `ticks_to_unipolar` -> `[0.0, 1.0]` across `172..=1811`).**
  - *Cost:* ~45 lines of pure integer bit shifts and clamped `f32` scaling.
  - *Blast radius:* Local to `bbcrsf`.
  - *Forecloses:* Implicit PWM microsecond (`1000..2000`) rounding loss.
  - *Adopter seam:* `bbpilot` and `bblink` read exact 11-bit ticks for switch thresholds and call `ticks_to_bipolar` / `ticks_to_unipolar` for `CrsfInput`; out-of-range receiver ticks (`< 172` or `> 1811`) clamp safely instead of exceeding `±1.0`.
- **Option B: Convert 11-bit ticks to `1000..2000 us` integer PWM first.**
  - *Cost:* Throws away ~39% of 11-bit stick resolution (`1639` ticks -> `1000` steps).
  - *Blast radius:* Coarser stick deadband and rate setpoints in `bbcore`.
  - *Forecloses:* Full 11-bit CRSF stick fidelity.

### Decision 3: `200 ms` Companion Link Timeout vs `300 ms` Mesh Teleop Deadman (`bbcore::CommandMux`)
- **Option A (Recommended): Track `last_companion_heartbeat_us` (`<= 200_000 us` required for `P2`/`P3`, else `P4: McuFailsafe`) separately from `CompanionCommand.timestamp_us` (`TeleopVelocity` age `> 300_000 us` clamps velocities to `0.0` while `bbnav` link heartbeat stays `<= 200_000 us`; `AutonomousVelocity` age `> 200_000 us` enters `McuFailsafe`).**
  - *Cost:* One `Option<u64>` heartbeat field on `CommandMux` (`update_companion_command` refreshes both unless heartbeat-only `Ping`/`LinkStatus` updates `note_companion_heartbeat`).
  - *Blast radius:* `crates/bbcore/src/mux.rs` (legacy `arbitrate_authority` preserved).
  - *Forecloses:* Keeping `CompanionTeleop` active when the companion UART cable itself is unplugged for `> 200 ms`.
  - *Adopter seam:* `bbpilot` calls `mux.note_companion_heartbeat(rx_us)` on any valid `bbwire` frame and `mux.update_companion_command(rx_us, cmd)` on `CompanionCommand`. If a caller only calls `update_companion_command`, UART loss still triggers `McuFailsafe` in `200 ms`, while `bbnav` relaying stale mesh teleop sticks (`> 300 ms`) triggers zero-velocity hold.
- **Option B: Single `CompanionCommand.timestamp_us` timer (`TeleopVelocity` zeroes at `200..=300 ms` and enters `McuFailsafe` only after `300 ms`).**
  - *Cost:* Zero extra fields, but violates `M1.4`'s `200 ms` UART wire-pull `McuFailsafe` deadline during teleop (`docs/ROADMAP.md:21`).
  - *Blast radius:* Delayed failsafe on physical companion crash during teleop.
  - *Forecloses:* Uniform `<= 200 ms` companion hardware-link failsafe across all modes.

### Decision 4: Pre-Arm Switch & Idle-Throttle Safety Latch (`bbcore::CommandMux`)
- **Option A (Chosen): Require observing a fresh CRSF input with `!arm_switch_active && throttle_norm <= 0.05` before latching `armed = true` on a subsequent `arm_switch_active && throttle_norm <= 0.05`; disarm immediately when `!arm_switch_active`, and clear both `armed` and `seen_clean_disarm` whenever an effective `CompanionMode::Disarmed` takes effect.**
  - *Cost:* Two booleans (`seen_clean_disarm`, `armed`) in `CommandMux`.
  - *Blast radius:* Contained in `CommandMux`.
  - *Forecloses:* Mid-air boot auto-arming or silent re-arming when a companion `Disarmed` command expires into `McuFailsafe` with the RC arm switch still held high.
  - *Adopter seam:* Callers read `mux.step(now_us).armed`; if power is applied with the radio arm switch already ON, throttle raised, or after an effective companion disarm + heartbeat expiry, `armed` stays `false` until the pilot cycles the arm switch OFF and back ON at idle throttle.
- **Option B: Stateless `armed = crsf.arm_switch_active` (or output-only `Disarmed` masking).**
  - *Cost:* Unsafe prop/thruster spin-up if powered on with arm switch hot or when companion heartbeat expires after a companion disarm.
  - *Blast radius:* Physical safety hazard on bench and field rigs.
  - *Forecloses:* Bench/field pre-arm safety compliance.

## Risks / Trade-offs

- **[Risk] Big-endian vs little-endian CRSF payload confusion** -> Mitigation: CRSF `RC_CHANNELS_PACKED` (`0x16`) is little-endian bit-packed whereas CRSF telemetry (`BATTERY_SENSOR` `0x08`, `GPS` `0x02`) uses big-endian integers; pin both with hand-computed byte-literal golden vectors.
- **[Risk] Uninverted vs inverted CRSF confusion** -> Mitigation: `bbcrsf` operates strictly on standard logic-level UART bytes (`420_000` 8N1); hardware inversion/pin selection (`UART4` vs `RCIN`) stays isolated to `firmware/bbpilot`.

## Migration Plan

1. Add `crc.workspace = true` to `crates/bbcrsf/Cargo.toml` and implement `bbcrsf` parser (`0x00`/`0xC8`/`0xEA`/`0xEC`/`0xEE` addresses, prefix payload decode), channel helpers, and telemetry packers.
2. Add `crates/bbcore/src/mux.rs` (`CommandMux`, `MuxOutput`, `CrsfInput` arm fields, `Disarmed` latch reset) while keeping `crates/bbcore/src/lib.rs:23` `arbitrate_authority` passing existing tests.
3. Verify golden vectors, exact `±1 us` timeout boundaries, and mutation kills before archiving `bbcrsf-m1-3a` into `openspec/specs/crsf-mux/spec.md`.

## Open Questions

None — Coby selected **Decision 3 Option A**; PR #12 review revision adds `0x00` broadcast address, forward-compatible CRSF payload prefix decoding, and `CompanionMode::Disarmed` latch clearing.
