# Design: `bbwire-m1-2a`

Architect: `gemini` (`gemini-3.1-pro`, `high`)

## Context

- `Cargo.toml:25-28` pins `serde` (`1.0`), `postcard` (`1.1`, `features = ["use-crc"]`), `cobs` (`0.3`), and `heapless` (`0.8`) with `default-features = false`.
- `crates/bbwire/Cargo.toml:9-12` already declares `serde`, `postcard`, and `cobs`, while `crates/bbwire/src/lib.rs:1-47` enforces `#![no_std]` + `#![forbid(unsafe_code)]` and defines `WIRE_PROTOCOL_VERSION = 1`, `VehicleDomain`, `CompanionCommand`, `CompanionMode`, and `ControlAuthority`.
- `crates/bbcore/src/lib.rs:6-60` consumes `CompanionCommand`, `CompanionMode`, and `ControlAuthority` directly in `arbitrate_authority` using microsecond `u64` timestamps (`COMPANION_TIMEOUT_US = 200_000`, `TELEOP_DEADMAN_US = 300_000`).
- `docs/ARCHITECTURE.md:27,60-63` specifies a 3 Mbps RTS/CTS UART trunk between `bbnav` and `bbpilot` framed with `postcard` + COBS, CRC32 integrity, and ping-pong microsecond clock sync.
- `Taskfile.yml:61-71` leaves `fmt:check` commented out of `verify` pending clean formatting on `main` (resolved in `8b2b50f`).

## Goals / Non-Goals

**Goals:**
- Zero-heap (`alloc`-free), `#![forbid(unsafe_code)]` wire framing and streaming decode over caller-owned buffers suitable for both STM32 DMA ring buffers (`bbpilot`) and Tokio serial readers (`bbnav`).
- Exact integer-microsecond (`i64`) clock offset estimation immune to `f32` precision loss after hours of uptime, with deterministic outlier rejection and bounded slew so UART stalls never falsely trip or mask the 200 ms `COMPANION_TIMEOUT_US` check.

**Non-Goals:**
- Hardware UART DMA or `tokio-serial` I/O tasks (deferred to Slice 4 / #7).
- Dynamic payload compression, fragmentation across multiple COBS packets, or encryption (Reticulum handles radio encryption in `bblink`; companion UART is point-to-point copper).

## Decisions

### Decision 1: Integrity & Framing Order (`postcard` CRC32 inside COBS `0x00` Delimiter)
- **Option A (Chosen): `postcard::to_slice_crc32` (`CRC_32_ISCSI`) -> `cobs::encode` + trailing `0x00` sentinel.**
  - *Cost:* Direct `crc` workspace dependency (`no_std`, already in `Cargo.lock` via `postcard/use-crc`) plus one scratch buffer or two-buffer encode/decode step.
  - *Blast radius:* Local to `crates/bbwire`.
  - *Forecloses:* Zero-copy in-place decoding of borrowed string/byte slices across frames (not needed; all `WireFrame` types are fixed `Copy` structs/enums).
  - *Adopter seam:* Callers pass `&mut [u8; MAX_FRAME_LEN]` to `encode_frame` and feed arbitrary UART byte chunks into `FrameDecoder::push_bytes` / `push_byte`; if a caller feeds mid-frame garbage or drops bytes, the decoder discards up to the next `0x00` sentinel and surfaces a typed `DecodeError` without panicking or wedging subsequent valid frames.
- **Option B: Manual trailing CRC32 appended after `postcard::to_slice`, or `postcard::to_slice_cobs` without explicit CRC32.**
  - *Cost:* Either duplicates `postcard`'s built-in `use-crc` path (violating Ponytail reuse) or drops CRC32 entirely (violating `AGENTS.md:8` and `docs/ARCHITECTURE.md:27`).
  - *Blast radius:* Divergent wire layout if another tool uses standard `postcard` CRC helpers.
  - *Forecloses:* Built-in `postcard::from_bytes_crc32` deserialization validation.

### Decision 2: Streaming Decoder State Machine & Overflow Recovery
- **Option A (Chosen): Const-generic `FrameDecoder<const N: usize = 256>` accumulating raw non-zero COBS bytes until `0x00`, with sticky `overflowed` state until the next `0x00` delimiter.**
  - *Cost:* ~60 lines of flat `#![no_std]` state-machine code.
  - *Blast radius:* Contained in `bbwire::FrameDecoder`.
  - *Forecloses:* Frames larger than `N` bytes (`N = 256` comfortably fits all fixed GNC frames, which serialize under 96 bytes).
  - *Adopter seam:* Callers instantiate `FrameDecoder::<256>::new()` once per RX stream. If a caller never resets after an oversized burst, `FrameDecoder` automatically drops bytes until the terminating `0x00`, emits `Err(DecodeError::FrameOverflow)` once, and cleanly decodes the very next frame.
- **Option B: `cobs::CobsDecoder` incremental decode directly into output buffer without sticky overflow tracking.**
  - *Cost:* Relies on caller manually re-initializing `CobsDecoder` on every error; mishandling mid-packet overflow risks splicing the tail of an oversized frame onto the next packet.
  - *Blast radius:* Subtle framing bugs in both `bbpilot` ISR/DMA loops and `bbnav` async loops.
  - *Forecloses:* Single-call self-healing stream semantics.

### Decision 3: Ping-Pong `ClockSync` Arithmetic & Filtering
- **Option A (Chosen): Signed `i128`-intermediate / `i64`-output NTP 4-timestamp offset `theta_us = ((t2 - t1) + (t3 - t4)) / 2` and `rtt_us = (t4 - t1) - (t3 - t2)`, gated by `rtt_us <= max_rtt_us` and bounded slew clamp `max_step_us` after initial lock.**
  - *Cost:* ~80 lines of integer math and config constants (`DEFAULT_MAX_RTT_US = 5_000`, `DEFAULT_MAX_SLEW_US = 500`).
  - *Blast radius:* Contained in `bbwire::ClockSync`.
  - *Forecloses:* Estimating continuous crystal PPM drift slope (unnecessary at 10–50 Hz `Ping` cadence where a 50 ppm crystal drifts only 1–5 µs between pings).
  - *Adopter seam:* `bbnav` records `t1` on `Ping` TX and `t4` on `Pong` RX (`bbpilot` fills `t2` RX and `t3` TX), calls `clock_sync.observe(t1, t2, t3, t4)`, and converts companion timestamps via `clock_sync.companion_to_mcu_us(now_us)` before stamping `CompanionCommand.timestamp_us`. If a caller ignores rejected outlier samples, `ClockSync` retains the last valid offset rather than jumping on OS scheduling spikes.
- **Option B: Floating-point (`f32`/`f64`) exponential moving average of offsets.**
  - *Cost:* `f32` loses 1 µs resolution after `2^24 µs` (~16.7 seconds of uptime!), corrupting timestamps within the first minute; `f64` wastes soft-float cycles on Cortex-M4F (`STM32F427` has single-precision FPU only).
  - *Blast radius:* Silent `COMPANION_TIMEOUT_US` (200 ms) false failsafes after minutes/hours of operation.
  - *Forecloses:* Exact microsecond determinism across multi-day uptime.

## Risks / Trade-offs

- **[Risk] Sequence-Matched `Pong` Reordering or Stale Replies** -> Mitigation: `Ping` / `Pong` carry `ping_seq: u32` plus `t1_companion_tx_us`; `ClockSync::observe` rejects negative RTT (`t4 < t1` or `t3 < t2`) and any sample exceeding `max_rtt_us`.
- **[Risk] Wire Version Mismatch Between Companion and MCU** -> Mitigation: `WireEnvelope.version` is checked against `WIRE_PROTOCOL_VERSION` immediately after CRC32 verification, returning `DecodeError::UnsupportedVersion(u8)` before payload dispatch.

## Migration Plan

1. Keep `VehicleDomain`, `CompanionCommand`, `CompanionMode`, and `ControlAuthority` re-exported at the `bbwire` crate root so `crates/bbcore/src/lib.rs` requires zero changes.
2. Add `WireEnvelope`, `WireFrame`, `McuTelemetry`, `LinkStatus`, `encode_frame`, `FrameDecoder`, and `ClockSync` with unit, golden-vector, corruption-corpus, and `cargo-mutants` / SHA-256 mutation checks.
3. Archive `openspec/changes/bbwire-m1-2a` into `openspec/specs/wire-link/spec.md` prior to marking the PR ready.

## Open Questions

None — wire framing (`postcard` + CRC32 + COBS) and ping-pong microsecond clock sync are already fixed by `AGENTS.md:8`, `docs/ARCHITECTURE.md:27,60-63`, and Issue #6.
