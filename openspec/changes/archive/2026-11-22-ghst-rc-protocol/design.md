# Design: `ghst-rc-protocol`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `crates/bbcrsf/src/lib.rs:5-91` exposes `parser` and `telemetry` for 2-wire `CRSF` (`0xC8`/`0x00`/`0xEA`/`0xEC`/`0xEE`, `420_000` baud, `CRC_8_DVB_S2` `0xD5`, channel ticks `172..=1811` centered at `992`) with `ticks_to_bipolar`, `ticks_to_unipolar`, and `ticks_to_switch_active`; `git log -S 'ghst'` and `git log -S 'Ghst'` confirm zero Ghost support exists in history.
- `crates/bbcrsf/src/parser.rs:219-310` implements `CrsfParser` as a fixed-array `#![no_std]` sliding window that checks declared frame length + `CRC-8`, decodes known payload prefixes (tolerating trailing extension bytes inside a CRC-valid frame), consumes CRC-valid unhandled packet types in full, and slides 1 byte on framing/CRC errors.
- `crates/bbcore/src/mux.rs:369-407` (`CommandMux::update_crsf`) sets `seen_clean_disarm = true` as soon as a fresh RC sample arrives with `link_quality > 0`, `!arm_switch_active`, and `throttle_norm <= 0.05`, then latches `armed = true` on the next `arm_switch_active && idle_throttle` frame (`CRSF_TIMEOUT_US = 150_000`).
- `docs/BOOTSTRAP.md:17`, `docs/ARCHITECTURE.md:28,40-55,102`, and `docs/ROADMAP.md:17,20` currently list only 2-wire `CRSF` (`PC6` `TX` + `PC7` `RX`) on `ARK FPV` `RC` (`USART6`).
- Tier-1 BSD-3 `PX4/PX4-Autopilot` (`src/lib/rc/ghst.{hpp,cpp}`, `src/drivers/rc/ghst_rc/ghst_telemetry.{hpp,cpp}`, `test_data/ghst_rc_channels.txt` at `ba31054992b00a5e59b73d1a1ce22b5b02efe312`) defines 420,000-baud single-wire `GHST`: `0x82` (`GHST_ADDR_FC`) uplink frames (`0x10..=0x12` 4x 12-bit primary sticks `>> 1` + 4x 8-bit aux `<< 3`, `0x13` primary sticks + `lq`/`rssi`/`rf_mode`/`tx_power_dbm`, `0x14..=0x1F` primary sticks) and `0x89` (`GHST_ADDR_RX`) little-endian 14-byte telemetry frames (`0x23` battery `10 mV`/`10 mA`/`10 mAh`, `0x25` GPS lat/lon `1e-7 deg` + alt `m`, `0x26` GPS speed `cm/s` + course `0.1 deg` + sats/home/flags).

## Goals / Non-Goals

**Goals:**
- Provide a `#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap `GHST` codec and pre-arm-safe multiplexed channel assembler in `crates/bbcrsf` sharing `CRSF`'s `420_000` baud, `CRC-8 DVB-S2`, and `172..=1811` domain.
- Document `ARK FPV` `RC` (`USART6`) single-wire half-duplex wiring (**Pin 3 `PC6` `USART6_TX`**, **Pin 2 `PC7` empty**) for Orqa Ghost Atto in `docs/{BOOTSTRAP,ARCHITECTURE,ROADMAP}.md`.

**Non-Goals:**
- `embassy-stm32` `USART6` (`Uart::new_half_duplex`) runtime task in `firmware/bbpilot` (remains in `#8` `M1.3b` once `#4`/`#7` land).
- EdgeTX / Orqa JR-bay ground Reticulum ingest (`M4.1`).

## Decisions

### Decision 1: Module Placement — `bbcrsf::ghst` vs Separate `crates/bbghst` Crate
- **Option A (Recommended): Host `pub mod ghst` inside `crates/bbcrsf` (`crates/bbcrsf/src/ghst.rs`).**
  - *Cost:* `bbcrsf` houses both 420k DVB-S2 RC codecs (`CRSF` and `GHST`).
  - *Blast radius:* `crates/bbcrsf/src/{lib,ghst}.rs` only; `Taskfile.yml:33` (`check:nostd`) and `Cargo.toml` need zero edits and do not collide with PR #15.
  - *Forecloses:* Building `CRSF` without `GHST` unless Cargo features are split later (~200 LOC `#![no_std]`, negligible on 2 MB H7 Flash).
  - *Adopter seam:* `bbpilot` (`#8`) and `bblink` (`M4.1`) import `bbcrsf::ghst::{GhstParser, GhstLinkTracker, ...}` and reuse `bbcrsf::{ticks_to_bipolar, ticks_to_unipolar, ticks_to_switch_active}`; existing `CRSF` callers require zero changes.
- **Option B: Introduce a separate `crates/bbghst` workspace crate.**
  - *Cost:* Duplicates `crc` wiring, tick-normalization functions, workspace manifests, `Taskfile.yml`, and `AGENTS.md` crate tables.
  - *Blast radius:* Conflicts with in-flight PR #15 on `firmware/bbpilot/Cargo.toml` and touches `Taskfile.yml` / `AGENTS.md` gates.
  - *Forecloses:* Zero-conflict parallel landing alongside PR #15.

### Decision 2: Multiplexed Aux Readiness vs Default-Filled 16-Channel Array (`CommandMux` Pre-Arm Safety)
- **Option A (Recommended): Pair stateless `GhstParser` with a stateful `GhstLinkTracker` that withholds `CommandMux`-ready snapshots until both `Ch 5–8` (`0x10`) and `GhstLinkStatistics` (`0x13`) arrive, and invalidates cached aux/link state across gaps `> 150_000 us`.**
  - *Cost:* ~50 LOC tracker struct in `crates/bbcrsf/src/ghst.rs`.
  - *Blast radius:* Contained in `crates/bbcrsf/src/ghst.rs` and `openspec/specs/crsf-mux/spec.md`.
  - *Forecloses:* Feeding `CommandMux` from a 4-channel-only Ghost mode that never transmits `0x10` (`Ch 5–8`) without explicitly opting into raw `GhstPacket` sticks.
  - *Adopter seam:* `bbpilot` (`#8`) MUST pass decoded `GhstPacket` frames through `GhstLinkTracker::push_packet(now_us, &pkt)` before calling `CommandMux::update_crsf`. If a caller instead defaulted unseen `Ch 5` to `992` (`false`), a boot/reconnect sequence starting on `0x11` -> `0x13` -> `0x10` (`test_data/ghst_rc_channels.txt:5-9`) would set `seen_clean_disarm = true` on `0x13` and hot-arm 4 ms later on `0x10` while the physical arm switch was held high.
- **Option B: Stateless `[u16; 16]` array with `992` or `0xFFFF` sentinel defaults (PX4 `ghst.cpp` style).**
  - *Cost:* Smaller `bbcrsf` API, pushes `0xFFFF` sentinel checks onto every MCU/host caller.
  - *Blast radius:* Any caller mapping `992` or `0xFFFF` directly through `ticks_to_switch_active` defeats `CommandMux`'s pre-arm latch on boot or RF reconnect.
  - *Forecloses:* Type-level enforcement of pre-arm switch readiness.

### Decision 3: Uplink Frame Scope — Tier-1 PX4 Standard `GHST` (`0x10..=0x1F`) vs Raw 12-Bit (`0x30..=0x3F`)
- **Option A (Recommended): Implement Tier-1 BSD-3 `PX4/PX4-Autopilot` `0x10..=0x1F` uplink (`0x7C0` center `>> 1` -> `992`) + `0x89` telemetry (`0x23`/`0x25`/`0x26`), consuming CRC-valid `0x30..=0x3F` frames as `GhstError::UnsupportedPacketType` (`// shortcut:`).**
  - *Cost:* Requires keeping Ghost TX `Raw 12 bits` disabled (the factory Orqa/Ghost `GHST` default).
  - *Blast radius:* 100% covered by `PX4/PX4-Autopilot` (`ba31054992b00a5e59b73d1a1ce22b5b02efe312`) in `PROVENANCE.md:10`.
  - *Forecloses:* `Raw 12 bits` (`0x30..=0x3F`, `0x800` center) until upgraded from Orqa's public spec.
  - *Adopter seam:* Leave Orqa/Ghost TX protocol set to standard `GHST`; if `Raw 12 bits` is enabled, `GhstParser` cleanly rejects `0x30..=0x3F` rather than mis-centering `2048` sticks at `1984` (`+64` tick offset).
- **Option B: Support both `0x10..=0x1F` and `0x30..=0x3F` immediately.**
  - *Cost:* Adds non-PX4 `0x800 -> 992` rescaling math and expands `PROVENANCE.md` / `AGENTS.md` vendor-spec citations before hardware arrives.
  - *Blast radius:* Touches `PROVENANCE.md` and `AGENTS.md`.
  - *Forecloses:* Strict 1:1 Tier-1 PX4 reference parity.

## Risks / Trade-offs

- **[Risk] Single-wire half-duplex TX echo on `PC6` (`USART6_TX`)** -> Mitigation: `GhstParser` recognizes both `0x82` (`GHST_ADDR_FC`) and `0x89` (`GHST_ADDR_RX`), consuming any echoed 14-byte `0x89` telemetry frame cleanly without false interior syncs while `GhstLinkTracker` updates RC state exclusively from `0x82` uplink packets.
- **[Risk] Ghost Atto `S` wire pinned into `ARK FPV` `RC` Pin 2 (`PC7`) instead of Pin 3 (`PC6`)** -> Mitigation: `docs/BOOTSTRAP.md` specifies Pin 3 (`PC6` `USART6_TX`) with Pin 2 (`PC7`) empty and notes STM32H7 `USART_CR2.SWAP` software recovery.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `ghst-rc-protocol` (`proposal.md` + `design.md`) and clear the `tasks.md` hold.
2. Implement `crates/bbcrsf/src/{lib,ghst}.rs` and update `docs/{BOOTSTRAP,ARCHITECTURE,ROADMAP}.md`; verify with `PX4` `ghst_rc_channels.txt` golden vectors, `cargo mutants -p bbcrsf -f crates/bbcrsf/src/ghst.rs`, and `task verify`.
3. Archive `openspec/changes/ghst-rc-protocol` into `openspec/changes/archive/<date>-ghst-rc-protocol/` + `openspec/specs/crsf-mux/spec.md`, obtain Codex Astra High review, and squash-merge.

## Open Questions

- **OPEN-Q-1 (Owner Ruling via Proposal Approval):** Confirm **Decision 1 Option A** (`bbcrsf::ghst`), **Decision 2 Option A** (`GhstLinkTracker` pre-arm readiness gate), and **Decision 3 Option A** (Tier-1 PX4 standard `0x10..=0x1F` `GHST` + `0x89` telemetry).
