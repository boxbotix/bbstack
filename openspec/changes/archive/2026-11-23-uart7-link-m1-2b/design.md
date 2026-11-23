# Design: `uart7-link-m1-2b`

Architect: `gemini` (`gemini-4-carbon`, `low`)

## Context

- `Cargo.toml:22-31` defines `#![no_std]` workspace crates without `tokio` or `tokio-serial`; `crates/bbnav/Cargo.toml:9-12` depends only on `bbcore` and `bbwire` (`git log -S 'tokio_serial'` is empty; `UART7` and `ttyAMA3` appear only in docs/specs).
- `crates/bbwire/src/{lib.rs:17-122,frame.rs:10-171,clock_sync.rs:4-160}` provides `WireEnvelope`, `FrameDecoder<MAX_WIRE_FRAME_LEN>` (`256` B), `encode_frame`, and integer `ClockSync` (`rtt_us = (t4 - t1) - (t3 - t2)`, `offset_us = ((t2 - t1) + (t3 - t4)) / 2`).
- `crates/bbcore/src/mux.rs:5-8,292-317,409-420` defines `CommandMux` (`200_000 us` companion heartbeat timeout decoupled from `300_000 us` `TeleopVelocity` deadman via `note_companion_heartbeat` and `update_companion_command`), and `crates/bbcore/src/param.rs:39-53,138-141` fixes `ParamBlock` v1 (`vehicle_domain: 0..=2`, reserved tail zeroed).
- `crates/bbnav/src/{lib.rs:1-9,main.rs:6-45,soak.rs:21-27,309-321}` implements synchronous `SoakTransport` (`bbnav soak`), explicitly deferring OS `/dev/ttyAMA*` `RTS`/`CTS` serial I/O to `#7` (`M1.2b`).
- `firmware/bbpilot/{Cargo.toml:7-26,Cargo.lock:427-480,build.rs:10-17}` locks `embassy-stm32 0.6.0` (`time-driver-tim15`) and `embassy-sync 0.8.0`, placing `RAM` in DMA-reachable `D1 AXISRAM` (`0x2400_0000`, `512 KB`). `bsp/mod.rs:55` clocks `APB1` (`UART7`) at `120 MHz`.
- `firmware/bbpilot/src/{main.rs:19-70,bsp/ark_h7.rs:42-46,1038-1220}` claims `DMA1_CH0`/`CH1` for `SPI1`, leaving `DMA1_CH2`/`CH3` and `UART7` (`PE8` `TX`, `PF6` `RX`, `PF8` `RTS`, `PE10` `CTS` per `docs/BOOTSTRAP.md:15-16`) unclaimed; `bsp/lucid_h7.rs:27-129` holds the `bsp-lucid-h7` stub.

## Goals / Non-Goals

**Goals:**
- Wire `ARK FPV` `UART7` with hardware `RTS`/`CTS` and ring-buffered DMA RX in `bbpilot` without permitting `CTS` stalls or unplugged cables to block the `1 kHz` reflex loop, while sharing a `#![no_std]`, mutation-tested `bbwire::trunk` responder state machine.
- Deliver `bbnav::trunk` (`tokio` + `tokio-serial`, `/dev/ttyAMA3` default, `--serial-port` portable to `/dev/ttyTHS*`) verified via deterministic `tokio::io::duplex` full-duplex loopback tests (`250 Hz` telemetry + `50 Hz` commands + `ClockSync` + corruption recovery).

**Non-Goals:**
- Reticulum mesh transport (`Phase 4` `bblink`), `USART6` `CRSF`/`GHST` hardware driver (`#8` `M1.3b`), `.mcap`/Foxglove (`M0.4`), and spline planning (`M2.3`).

## Decisions

### Decision 1: `bbpilot` `UART7` Task Topology & `CTS` Backpressure Isolation
- **Option A: Split `Uart::new_with_rtscts` into dedicated Embassy RX (`RingBufferedUartRx` on `DMA1_CH3`) and TX (`UartTx` on `DMA1_CH2` with bounded write timeout and `Pong`-first priority) tasks bridged to the `1 kHz` loop via `embassy_sync::watch::Watch`, backed by `#![no_std]` `bbwire::trunk::McuTrunkEndpoint`.**
  - *Cost:* Adds `embassy-sync = "0.8"` to `firmware/bbpilot/Cargo.toml` (`0` new lockfile crates) + ~130 LOC in `crates/bbwire/src/trunk.rs` and ~180 LOC in `bbpilot`.
  - *Blast radius:* `crates/bbwire/src/{lib.rs,trunk.rs}` and `firmware/bbpilot/{Cargo.toml,src/main.rs,src/bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}}`.
  - *Forecloses:* Inline `UART7` writes inside `main`'s `1 kHz` loop.
  - *Adopter seam:* Consumers subscribe to `COMMAND_WATCH` for `(rx_mcu_us, CompanionCommand)` while the `1 kHz` loop publishes `250 Hz` `McuTelemetry` onto `TELEMETRY_WATCH` without awaiting UART I/O; if `PE10` (`CTS`) stalls HIGH, `1 kHz` IMU/PWM execution and `RingBufferedUartRx` drain continue unimpeded, `t3_mcu_tx_us` is stamped at actual TX dispatch (keeping `(t3 - t2)` free of TX-queue bias), and stale telemetry frames overwrite in place instead of queueing latency.
- **Option B: Poll `UART7` RX and await `Uart::write` inline inside `main`'s `1 kHz` loop.**
  - *Cost:* ~60 fewer LOC in `bbpilot` and no `embassy-sync` Cargo entry.
  - *Blast radius:* Couples `1 kHz` `SPI1` IMU, `CommandMux`, and PWM timing directly to `PE10` (`CTS`) line state.
  - *Forecloses:* Deterministic `1 kHz` loop bounds whenever `CTS` asserts backpressure or the companion cable is unplugged, and omits the command `Watch` channel required by `#7`.
  - *Adopter seam:* Any downstream controller assumes `1 ms` ticks, but unplugging or stalling the companion freezes `main` unless every caller wraps UART writes manually.

### Decision 2: Default Trunk Baud Rate & Unplugged-Harness Pin Pulls (`PF6` `RX`, `PE10` `CTS`)
- **Option A: Default to `921_600` bps (configurable across `921_600..=3_000_000` bps; `120 MHz` `APB1` yields `+0.16%` error at `921.6k` and `0.00%` at `1M`/`1.5M`/`2M`/`3M`) with `rx_pull = Pull::Up` (`PF6`) and `cts_pull = Pull::Up` (`PE10` active-low `nCTS` inhibited when unplugged, paired with a bounded `5 ms` TX timeout).**
  - *Cost:* `250 Hz` `McuTelemetry` + `40 Hz` `Pong` uses ~25% link airtime at `921.6k` vs ~8% at `3M`; unplugged TX hits the bounded timeout until a companion drives `CTS` LOW.
  - *Blast radius:* `firmware/bbpilot/src/bsp/ark_h7.rs` and `crates/bbnav/src/trunk.rs` CLI defaults (`--baud 921600`).
  - *Forecloses:* >90 KB/s single-direction throughput without passing `--baud 2000000` or `3000000`.
  - *Adopter seam:* Works identically across `ARK Just A Pi` `/dev/ttyAMA3`, `ARK Just A Jetson` `/dev/ttyTHS*`, and POSIX USB-UART bench adapters without non-standard `BOTHER` ioctls; if operators boot with the 5-wire cable disconnected, `PF6` stays idle-mark (zero floating framing-error storms) and `PE10` suppresses stray TX bursts into unpowered companion pins.
- **Option B: Default to `3_000_000` bps with `cts_pull = Pull::Down` (always Clear-To-Send when unplugged).**
  - *Cost:* Breaks standard macOS `termios` / common bench USB-UART bridges out of the box and drives `PE8` TX edges while a companion is unpowered/rebooting.
  - *Blast radius:* Bench bring-up workflows and `bbnav` CLI defaults.
  - *Forecloses:* Zero-flag `921.6k` bench interoperability and hardware `CTS` inhibit during companion high-Z reset.
  - *Adopter seam:* Bench users must override `--baud` on non-Linux hosts and risk back-driving `TX` before companion UART GPIOs initialize.

### Decision 3: `crates/bbnav` Async Trunk Seam & `soak.rs` Coexistence
- **Option A: Add `crates/bbnav/src/trunk.rs` over generic `AsyncRead + AsyncWrite` (`tokio` + `tokio-serial` `5.5` with `FlowControl::Hardware`, `/dev/ttyAMA3` default), correlating `(ping_seq, t1)` before `ClockSync::observe`, exposing `tokio::sync::watch` telemetry/health channels + `bbnav trunk` CLI while preserving synchronous `crates/bbnav/src/soak.rs`.**
  - *Cost:* Adds MIT `tokio` (`1`, `rt`/`rt-multi-thread`/`io-util`/`time`/`sync`/`macros`) and `tokio-serial` (`5.5`, `default-features = false`, no `libudev`) to workspace/`bbnav`.
  - *Blast radius:* `Cargo.toml`, `Cargo.lock`, and `crates/bbnav/{Cargo.toml,src/lib.rs,src/main.rs,src/trunk.rs,src/soak.rs}`.
  - *Forecloses:* Blocking thread-per-port serial I/O in `bbnav`.
  - *Adopter seam:* `M0.4` Foxglove/`.mcap`, `M1.5` MAVLink `0xB1`, and `M2.3` planners consume `CompanionTrunkHandle` identically over `/dev/ttyAMA3`, `/dev/ttyTHS*`, or paused-clock `tokio::io::duplex`; commands staged before `ClockSync::is_locked()` stay gated until `40 Hz` `Ping`/`Pong` locks the offset, preventing unstamped `CompanionCommand` frames.
- **Option B: Rewrite `crates/bbnav/src/soak.rs` (`SoakTransport`) onto async `tokio` and merge `soak` with `trunk`.**
  - *Cost:* Rewrites `M1.4a` (`#9`) deterministic fault-soak runner and existing spec-attributed tests (`soak.rs:609-987`).
  - *Blast radius:* Modifies `fault-soak` capability code outside `#7`.
  - *Forecloses:* Zero-runtime synchronous `SoakTransport` fault campaigns.
  - *Adopter seam:* Callers of `run_soak` must spin up a Tokio runtime even for pure in-memory `CommandMux` deadline sweeps.

## Risks / Trade-offs

- **[Risk] UART `Overrun`/`Framing` drops interior bytes before `0x00`, splicing two half-frames** -> Mitigation: `McuTrunkEndpoint::note_hardware_rx_error()` increments `crc_error_count` and poisons `FrameDecoder` until the next `0x00` delimiter before resuming decode.
- **[Risk] Host scheduler jitter causing flaky `tokio::io::duplex` timing tests** -> Mitigation: Use `tokio::time::Instant` and `#[tokio::test(start_paused = true)]` so `250 Hz` telemetry, `50 Hz` commands, `40 Hz` `Ping`, and `200 ms` stale-link transitions run deterministically in virtual time.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `uart7-link-m1-2b` (`proposal.md` + `design.md`) and clear the `1.1` hold in `tasks.md`.
2. Implement `#![no_std]` `crates/bbwire/src/trunk.rs` with unit + `cargo-mutants` checks.
3. Wire `UART7` DMA + `embassy-sync` bridge in `firmware/bbpilot` (`bsp-ark-h7` + `bsp-lucid-h7` ELFs) and `crates/bbnav/src/trunk.rs` + `tokio::io::duplex` loopback suite, archive `uart7-link-m1-2b`, pass `task verify`, and request cross-provider review.

## Open Questions

- **OPEN-Q-1 (Needs Owner Ruling — Decision 1):** Approve **Option A** (split `RingBufferedUartRx` + bounded-timeout `UartTx` tasks bridged via `embassy_sync::watch::Watch` and `#![no_std]` `bbwire::trunk::McuTrunkEndpoint`) or **Option B** (inline `UART7` polling/writes in `main`)?
- **OPEN-Q-2 (Needs Owner Ruling — Decision 2):** Approve **Option A** (`921_600` bps default, configurable `921_600..=3_000_000` bps, with `PF6` `rx_pull = Pull::Up` and `PE10` `cts_pull = Pull::Up` + `5 ms` TX timeout) or **Option B** (`3_000_000` bps default with `cts_pull = Pull::Down`)?
- **OPEN-Q-3 (Needs Owner Ruling — Decision 3):** Approve **Option A** (dedicated `bbnav::trunk` generic `AsyncRead + AsyncWrite` + `tokio-serial` `FlowControl::Hardware` module alongside untouched `soak.rs`) or **Option B** (merge async serial trunk into `SoakTransport`)?
