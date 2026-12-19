# Proposal: Remove hard-coded channel map and ARK wiring from `bbcrsf` public API

Track: `design` (changes RC channel mapping, switch thresholds, and bus-wiring API on safety-path files `crates/bbcrsf/src/{lib.rs,rc_link.rs,ghst.rs}`, `crates/bbcore/src/param.rs`, and `firmware/bbpilot/src/{rc.rs,bsp/ark_h7.rs}`, and modifies `crsf-mux` and `param-store` specs)
Addresses: #52
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, high) sha256:4f1e5f3a6eb7

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a vehicle receives radio sticks or switches on a custom channel order or switch threshold:** the radio library projects raw channels once through a caller-supplied channel map (defaulting to today's roll, pitch, throttle, yaw, arm, and override channels and switch threshold) where the four stick roles may take any pairwise-distinct order within primary channels 1–4 (`0..4`) and the arm and override switches may take any two distinct channels within auxiliary channels 5–8 (`4..8`), with thresholds compared inclusively in `993..=1811` (so callers choose a threshold no higher than their receiver's decoded high, such as `1808` on single-wire `GHST` `Ch 5–8` or `1811` on `CRSF`). Any map placing a role outside its base bank, duplicating a channel, or selecting a midpoint-or-below or out-of-range threshold is rejected when constructed; nothing fails at run time, no vehicle behaves differently from base, `CommandMux` pre-arm and failsafe logic stays byte-identical to base, and no flash parameter layout changes until runtime radio-map provisioning exists.
- **When firmware selects or stores a radio wiring mode on boot or across board ports:** both the radio library and the parameter store name receiver modes by electrical wiring (automatic scan, single-wire half-duplex, two-wire full-duplex, and swapped single-wire half-duplex) rather than board pin labels while keeping stored flash byte values identical, so existing boards boot and link identically with zero physical behavior change while board-specific pin assignments stay inside board support code.
- **When firmware allocates the receiver direct-memory-access ring buffer on the flight controller:** the buffer size is defined directly inside board firmware rather than exported by the radio protocol library, keeping the same thirty-two-byte ring capacity and receive behavior on the vehicle while lowering all board, pin, and peripheral references in the radio library to zero under the boundary check.

## Why

`bbcrsf`'s public API bakes in vehicle channel policy and ARK board wiring:
- `RcMuxSnapshot` (`rc_link.rs:104-207`) and `GhstMuxSnapshot` (`ghst.rs:635-671`) hard-code AETR order, channel 5 arm, channel 6 override, and a `1500`-tick threshold (`lib.rs:85,128-129`).
- `RcPhysicalBus` (`rc_link.rs:56-84`) and `bbcore::param::RcReceiverMode` (`param.rs:73-112`) embed ARK pins (`Pc6`, `Pc7`) in variant names.
- `RC_USART6_DMA_RING_BYTES` (`rc_link.rs:434`, re-exported at `lib.rs:49`) exports a firmware DMA constant from the protocol crate, accounting for 61 boundary-ratchet hits across `crates/bbcrsf/src/`.

## What Changes

- Introduce a `#![no_std]` `Copy` validated `RcChannelMap` (`AETR_DEFAULT` / `Default`) accepting pairwise-distinct stick roles within `Ch 1–4` (`0..4`), distinct arm/override switch roles within `Ch 5–8` (`4..8`), and inclusive switch thresholds in `993..=1811` (rejecting roles outside their base banks at construction), and project once through `RcMuxSnapshot::to_crsf_input(&RcChannelMap)`. Use `RcMuxSnapshot::from_ghst` for GHST, keeping base `seen_ch9_to_12` / `seen_ch13_to_16` flags on `GhstMuxSnapshot`, removing fixed GHST accessors and derived stick/switch fields on `RcMuxSnapshot`, and returning `crates/bbcore/src/mux.rs` (and `CrsfInput`) byte-identical to base; parameterize `ticks_to_switch_active(ticks, threshold_ticks)`; pass `&RcChannelMap::AETR_DEFAULT` directly at firmware and SITL projection sites.
- Rename `RcPhysicalBus` variants (`GhstHalfDuplex`, `CrsfFullDuplex`, `GhstHalfDuplexSwapped`) and `bbcore::param::RcReceiverMode` variants in lockstep while preserving raw wire bytes `0..=3` bit-for-bit.
- Move `USART6_DMA_RX_RING_BYTES = 32` directly into `firmware/bbpilot/src/bsp/ark_h7.rs`, remove `RC_USART6_DMA_RING_BYTES` and board/pin comments from `crates/bbcrsf/src/`, and lower `tools/boundary-baseline.txt`.

Out of scope: mapping stick or switch roles onto `Ch 9–16` (or sticks on aux / switches on primary) until a provisioning caller needs them, persisting `RcChannelMap` in `BBPM` Flash records, adding `aux_posture_stand` (`M2`/`M3` legged `P1`), or changing `bbcore::CommandMux` pre-arm or `#31`/`#32` failsafe rules.

## Impact

- `crates/bbcrsf/src/{lib.rs,rc_link.rs,ghst.rs}`, `crates/bbcore/src/param.rs`, `firmware/bbpilot/src/{rc.rs,bsp/ark_h7.rs}`, `crates/bbsim/src/reflex_node.rs`, `tools/boundary-baseline.txt`, `docs/hardware/bench-wiring.md`, `docs/architecture/control-mux-and-protocols.md`, `openspec/specs/{crsf-mux,param-store}/spec.md` (`crates/bbcore/src/mux.rs` returns byte-identical to base). No gate files touched.
