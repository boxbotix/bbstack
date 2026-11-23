# Design: `usart6-rc-m1-3b`

Architect: `gemini` (`gemini-3.1-pro`, `low`)

## Context

- `crates/bbcrsf/{Cargo.toml:9-14,src/lib.rs:5-92,src/parser.rs:17-53,219-260,src/ghst.rs:45-68,574-947}` provides `#![no_std]` `CrsfParser` (`64` B), `GhstParser` (`18` B), and `GhstLinkTracker` (`150_000 us` aux/link readiness) with `crc` as its sole non-dev dependency; `git log -S 'CrsfLinkTracker'` is empty, and `crates/bbsim/src/fault_soak.rs:167-191` caches `crsf_link_quality` inline without `0x14` age expiry or `lq > 100` rejection.
- `crates/bbcore/src/{mux.rs:5-8,29-49,369-460,param.rs:40-53,113-141}` defines `CommandMux::update_crsf(CrsfInput)` (`150_000 us` timeout, `throttle_norm <= 0.05` pre-arm latch) and `ParamBlock` v1 (`buf[40..48]` zero-filled reserved padding).
- `docs/BOOTSTRAP.md:17-19` maps `ARK FPV` `RC` (`USART6`, `420_000` baud uninverted; `120 MHz` `APB2` at `firmware/bbpilot/src/bsp/mod.rs:56` gives `419,580.4` bps = `-0.10%` error): Pin 3 = `PC6` (`USART6_TX`, 1-wire `GHST` `S` with Pin 2 empty), Pin 2 = `PC7` (`USART6_RX`, 2-wire `CRSF` `TX` alongside `PC6` `TX`).
- `firmware/bbpilot/{Cargo.toml:7-26,build.rs:10-17,src/main.rs:13,80-119,src/trunk.rs:54-73}` places `RAM` in DMA-reachable `D1 AXISRAM` (`0x2400_0000`), imports `bbcrsf as _` unused, and guards `!safe.armed` at `main.rs:89-96` pending `#8` and `M0.3` mixers.
- `firmware/bbpilot/src/bsp/{ark_h7.rs:46-53,454-562,1044-1124,1211-1219,lucid_h7.rs:28-134}` binds `DMA1_CH0..3` (`SPI1` + `UART7`), leaving `DMA1_CH4`/`DMA1_CH5` and `USART6` free in `embassy-stm32 0.6.0` (`Uart::new`, `Uart::new_half_duplex`, `Uart::new_half_duplex_on_rx`, `OutputConfig::OpenDrainPullUp`, `HalfDuplexReadback`).

## Goals / Non-Goals

**Goals:**
- Deliver `< 2 ms` hardware-isolated `DirectCrsfOverride` on `ARK FPV` `USART6` across both 1-wire half-duplex `GHST` (`PC6`) and 2-wire `CRSF` (`PC6`/`PC7`) at `420_000` baud without perturbing the `1 kHz` IMU/PWM loop, backed by a mutation-tested `#![no_std]` `bbcrsf::rc_link` state machine.
- Preserve `BBPM` v1 Flash binary compatibility, disarmed boot safety, and `bsp-lucid-h7` compile parity.

**Non-Goals:**
- Ground JR-bay / USB Reticulum `CRSF`/`GHST` ingest (`Phase 4` `M4.1`), Ghost `Raw 12-bit` `0x30..=0x3F` rescaling (`ghst.rs:377` shortcut), and domain attitude/surface mixers (`#22` `M0.3`).

## Decisions

### Decision 1: `USART6` Physical Topology Selection (`1-Wire GHST on PC6` vs `2-Wire CRSF on PC6/PC7`)
- **Option A: Persist `RcReceiverMode` (`0 = Auto` default, `1 = GhstHalfDuplexPc6`, `2 = CrsfFullDuplexPc6Pc7`, `3 = GhstHalfDuplexPc7` via `new_half_duplex_on_rx`) in `ParamBlock` byte `40`, with passive `250 ms` alternating `Auto` scan locking on valid CRC-8 uplink frames and re-scanning only after `> 1_000 ms` silence.**
  - *Cost:* ~85 LOC `Peri::clone_unchecked` driver state machine in `ark_h7.rs` (same ownership pattern as `ArkSpi1Bus` at `ark_h7.rs:471-562`) + 1 field in `ParamBlock`.
  - *Blast radius:* `crates/bbcore/src/param.rs`, `crates/bbcrsf/src/rc_link.rs`, and `firmware/bbpilot/src/bsp/{ark_h7.rs,lucid_h7.rs}`.
  - *Forecloses:* Sub-`250 ms` cold-plug lock when the non-initial scan slot is wired unless `rc_receiver_mode` is pinned to `1..=3`.
  - *Adopter seam:* Existing Bank 2 `BBPM` v1 Flash sectors (`buf[40] == 0`) decode directly as `Auto` with zero migration; stock firmware auto-locks onto either Orqa Ghost Atto (Pin 3 `PC6` `OpenDrainPullUp`) or ELRS/Tracer `CRSF` (Pins 2–3 `PC7`/`PC6` `Pull::Up`) with zero TX drive during scan, and once locked runs continuous DMA RX (`< 2 ms` override).
- **Option B: Static `ParamBlock` / compile-time receiver topology only (no runtime `Auto` scan across `PC6` half-duplex vs `PC7` RX).**
  - *Cost:* ~60 fewer LOC in `ark_h7.rs` (`USART6` initialized once at boot).
  - *Blast radius:* Stock firmware is deaf to whichever wiring (`PC6` 1-wire `GHST` vs `PC7` 2-wire `CRSF`) is not the hardcoded default until a Flash param CLI lands.
  - *Forecloses:* Plug-and-play bench switching between Ghost Atto and ELRS/Tracer receivers on one flashed image.
  - *Adopter seam:* Bench users with the non-default receiver get zero RC frames if they do nothing and must edit defaults + reflash over SWD.

### Decision 2: `#![no_std]` MCU RC Link State Machine Placement (`bbcrsf::rc_link` vs Inline `bbpilot`)
- **Option A: Implement `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc `bbcrsf::rc_link` (`CrsfLinkTracker` + `McuRcEndpoint` + `RcMuxSnapshot`) and bridge `USART6` `RingBufferedUartRx` (`DMA1_CH5`, `256` B ring in `D1 AXISRAM`) to `1 kHz` `main` via `firmware/bbpilot/src/rc.rs` (`embassy_sync::watch::Watch`).**
  - *Cost:* ~220 LOC in `crates/bbcrsf/src/rc_link.rs` + ~110 LOC in `firmware/bbpilot/src/rc.rs` (`0` new Cargo dependencies; `bbcrsf` stays independent of `bbcore`).
  - *Blast radius:* `crates/bbcrsf/src/{lib.rs,rc_link.rs}` and `firmware/bbpilot/src/{main.rs,rc.rs,bsp/ark_h7.rs,bsp/lucid_h7.rs}`.
  - *Forecloses:* Ad-hoc untested `CRSF`/`GHST` link-health logic inside `firmware/bbpilot`.
  - *Adopter seam:* `CrsfLinkTracker` enforces `0x14` `uplink_link_quality` `1..=100` validation, `300_000 us` (`3x` `10 Hz`) stats expiry, `150_000 us` `0x16` channel expiry, and immediate `lq == 0` disconnect alongside `GhstLinkTracker`; `26`-byte `CRSF` (`619 us`) or `14`-byte `GHST` (`333 us`) + `1 kHz` `CommandMux::step` (`<= 1_000 us`) guarantees `< 1.7 ms` (`< 2 ms`) override.
- **Option B: Embed `CrsfParser`/`GhstParser` state directly inside `firmware/bbpilot/src/bsp/ark_h7.rs`.**
  - *Cost:* ~120 fewer LOC in `crates/bbcrsf`.
  - *Blast radius:* Places RC link-quality expiry, protocol locking, and UART overrun recovery inside excluded `firmware/bbpilot` outside `cargo test --workspace` and `cargo mutants`.
  - *Forecloses:* Host unit and mutation testing of MCU RC arbitration edge cases (`.agents/protocol.md` § 3).
  - *Adopter seam:* Regression detection relies solely on manual bench RF testing.

### Decision 3: Physical `PE6` (`nARMED`) & `USART6` Downlink Behaviour Before `M0.3` (`#22`) Mixers
- **Option A: Keep `board.enforce_disarmed()` (`PE6` high-Z + `900 us`/`1500 us` disarmed PWM) unconditionally in `main.rs` via an explicit `// shortcut:` until `#22` (`M0.3` mixers) lands, and keep `USART6` passive RX-only until `M2.2` battery/GNSS telemetry sources exist.**
  - *Cost:* `McuTelemetry.armed` (`board.is_armed()`) stays `false` until `#22` wires `SafeEnvelope` -> domain mixer -> `apply_actuators`.
  - *Blast radius:* `firmware/bbpilot/src/main.rs:88-96` (`4` lines).
  - *Forecloses:* Driving `PE6` LOW (`1_000 us` armed motor idle) on unstabilized ESCs prior to `M0.3` or colliding on single-wire `PC6` with placeholder `0x89` telemetry.
  - *Adopter seam:* Bench tests verify `< 2 ms` `DirectCrsfOverride` preemption via `McuTelemetry.active_authority` and `defmt` logs with zero risk of unstabilized motor spin; `#22` replaces the `main.rs` shortcut with mixer outputs.
- **Option B: Drive `board.apply_actuators(safe.armed, &[0.0; ACTUATOR_CHANNELS])` + `board.poll_arm_latch()` now (`PE6` LOW, `1_000 us` motor idle when armed) and transmit `2 Hz` `CRSF` `FLIGHT_MODE` (`0x21`) frames on 2-wire `CRSF` (`DMA1_CH4`).**
  - *Cost:* ~45 extra LOC for `USART6` TX + mode strings; arming `Ch 5` spins attached ESCs at `1_000 us` idle without `M0.3` rate stabilization.
  - *Blast radius:* `firmware/bbpilot/src/{main.rs,rc.rs,bsp/ark_h7.rs}`.
  - *Forecloses:* Hardware-enforced zero motor spin when toggling `Ch 5` on an armed rig before `#22`.
  - *Adopter seam:* Operators must remove props before arming on the bench, while `M1.4b` (`#9`) can probe `PE6` LOW->high-Z hardware transitions directly.

## Risks / Trade-offs

- **[Risk] `USART6` RX `Overrun`/`Framing` during `420_000` baud bursts** -> Mitigation: `DMA1_CH5` `RingBufferedUartRx` (`256` B in `D1 AXISRAM`) drains asynchronously; on `Err(_)`, `rc::record_rc_uart_error()` resets active parsers, increments RC error counters, and calls `rx.start_uart()`.
- **[Risk] Floating `PC6`/`PC7` noise when no RC receiver is plugged in** -> Mitigation: `OutputConfig::OpenDrainPullUp` (`PC6`) and `rx_pull = Pull::Up` (`PC7`) hold idle-mark HIGH so disconnected pins cannot trigger framing-interrupt storms.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `usart6-rc-m1-3b` (`proposal.md` + `design.md`) and clear task `1.1` hold in `tasks.md`.
2. Implement `RcReceiverMode` (`bbcore::param`) and `#![no_std]` `bbcrsf::rc_link` with unit + `cargo mutants` verification.
3. Wire `USART6` DMA/interrupt RC task + `1 kHz` `CommandMux` bridge in `firmware/bbpilot` (`bsp-ark-h7` + `bsp-lucid-h7`), archive `usart6-rc-m1-3b`, pass `task verify`, and request cross-provider review.

## Open Questions

- **OPEN-Q-1 (Needs Owner Ruling — Decision 1):** Approve **Option A** (`RcReceiverMode` in `ParamBlock` byte `40` defaulting to passive `250 ms` `Auto` scan across `PC6` 1-wire `GHST` and `PC6`/`PC7` 2-wire `CRSF`) or **Option B** (static mode only without `Auto` scan)?
- **OPEN-Q-2 (Needs Owner Ruling — Decision 2):** Approve **Option A** (mutation-tested `#![no_std]` `bbcrsf::rc_link` + `embassy-sync` `Watch` bridge) or **Option B** (inline parser glue in `bbpilot`)?
- **OPEN-Q-3 (Needs Owner Ruling — Decision 3):** Approve **Option A** (hold `PE6` `nARMED` disarmed via `// shortcut:` until `#22` `M0.3` mixers land, passive RX-only `USART6`) or **Option B** (stage `[0.0; 9]` armed-idle `PE6` LOW on RC arm + `2 Hz` `CRSF` `FLIGHT_MODE` TX now)?
