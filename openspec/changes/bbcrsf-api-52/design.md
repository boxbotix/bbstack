# Design: Remove hard-coded channel map and ARK wiring from `bbcrsf` public API

## Context

- `crates/bbcrsf/src/lib.rs:49-50,85,128-129`: re-exports `RC_USART6_DMA_RING_BYTES`, `RcMuxSnapshot`, `RcPhysicalBus`; defines `CRSF_SWITCH_HIGH_TICKS = 1500` and `ticks_to_switch_active(ticks)` (called only inside `crates/bbcrsf`).
- `crates/bbcrsf/src/rc_link.rs:54-84,104-207,424-434,461-466,2172-2238`: `RcPhysicalBus` variants name ARK pins (`GhstHalfDuplexPc6`, `CrsfFullDuplexPc6Pc7`, `GhstHalfDuplexPc7`); `RcMuxSnapshot` duplicates raw `channels: [u16; 16]` alongside pre-projected AETR/Ch5/Ch6/`1500` fields (causing `disconnect()` to report `throttle_norm = 0.0` while rollback reports `0.5`); `RC_USART6_DMA_RING_BYTES = 32` is exported here. `git log -S` confirms `a34e0ba` (#8/#27) introduced both `RcPhysicalBus` and `RC_USART6_DMA_RING_BYTES`.
- `crates/bbcrsf/src/ghst.rs:344-347,566,633-671,700-701,795-816,866-873`: `GhstMuxSnapshot` hard-codes AETR/Ch5/Ch6/`1500` accessors; GHST `Ch 5–16` decode as `byte << 3` (highest nominal decoded value `1808`, not `1811`); `GhstLinkTracker` already tracks `last_ch9_to_12_us` / `last_ch13_to_16_us` (`Option<u64>`) and resets expired banks to `992` (`GHST_TICKS_MID`). Line `566` names `USART6` (`PC6`).
- `crates/bbcore/src/param.rs:71-112,170,185-195,302-305`: `RcReceiverMode` mirrors `RcPhysicalBus`'s pin-named variants (`raw` `0..=3`, default `1`); `BBPM` v2 enforces zero padding on `buf[128..240]`. No external caller reads derived fields on `RcMuxSnapshot` or `GhstMuxSnapshot` — only `firmware/bbpilot/src/rc.rs:179,204` and `crates/bbsim/src/reflex_node.rs:181` call `to_crsf_input()`.
- `firmware/bbpilot/src/bsp/ark_h7.rs:24,1480,1519-1617`, `firmware/bbpilot/src/rc.rs:24,52,111-123,179,204`, `crates/bbsim/src/reflex_node.rs:8-10,76,181`, `tools/boundary-baseline.txt:5-8`: `ark_h7.rs:1480` is the sole non-test consumer of `RC_USART6_DMA_RING_BYTES`; `crates/bbcrsf/src/` has `61` boundary-ratchet hits (`ghst.rs:1`, `lib.rs:1`, `rc_link.rs:59`).

## Goals / Non-Goals

- **Goals:** Parameterize channel mapping and switch thresholds in `bbcrsf` with validated defaults matching today's behavior; preserve GHST pre-arm and armed RC-loss safety when mapped channels use `Ch 9–16`; replace pin-named bus variants with wiring-topology names; move the DMA ring constant to firmware and drop `crates/bbcrsf/src/` boundary hits to `0`.
- **Non-Goals:** Changing `BBPM` Flash layout for persisted channel maps, adding future `aux_posture_stand` (`M2`/`M3` legged `P1`), or altering `#31`/`#32` failsafe rules.

## Decisions

### Decision 1: Raw-channel snapshots with validated `RcChannelMap` parameter at `to_crsf_input`

- **Option A (Recommended):** Add `#![no_std]` `Copy` `RcChannelMap` (private validated fields + `RcChannelMap::new(...) -> Result<Self, RcChannelMapError>` + `const AETR_DEFAULT` / `Default`) enforcing 6 pairwise-distinct indices in `0..16` (`roll`, `pitch`, `throttle`, `yaw`, `arm`, `override_sw`) and thresholds in the common range `(CRSF_TICKS_MID + 1)..=CRSF_TICKS_MAX` (`993..=1811`, ensuring midpoint/reset `992` is always `false`). Thresholds compare inclusively against decoded ticks. Choose a threshold no higher than the receiver's decoded high (GHST `Ch 5–16` decode as `byte << 3`, so within nominal range the highest decoded high is `1808` and will not engage at `1811`). Test GHST auxiliary highs of `1808` against `1808` and `1811`, and CRSF `1811` against `1811`. Project once through `RcMuxSnapshot::to_crsf_input(&map)`. Use the existing `RcMuxSnapshot::from_ghst` conversion for GHST, carrying the tracker's two optional bank timestamps (`last_ch9_to_12_us`, `last_ch13_to_16_us`) in place of the seen flags. Remove the fixed GHST accessors and derived stick/switch fields from `RcMuxSnapshot` (`Some(last_frame_us)` for CRSF, `None` on disconnect). When `link_quality == 0` or any mapped channel lies in an unseen/expired GHST aux bank (`8..12` or `12..16`), `to_crsf_input` fails closed (`link_quality = 0`, switches `false`, zero sticks); otherwise `last_frame_us = min(self.last_frame_us, required_bank_us...)`. Update `ticks_to_switch_active(ticks, threshold_ticks)` (retaining `CRSF_SWITCH_HIGH_TICKS = 1500`). Firmware and SITL pass `&RcChannelMap::AETR_DEFAULT` directly at the projection sites, including synthetic disconnects. Keep the persistence deferral (`// shortcut:`) at the firmware call site (no `BBPM` Flash schema change).
  - *Cost:* Medium (~115 lines in `bbcrsf`, ~6 lines across `rc.rs` and `reflex_node.rs`, plus updated `bbcrsf` unit tests and new non-AETR / GHST `Ch 9–16` / `1808` vs `1811` threshold tests).
  - *Blast radius:* Zero behavior change under `AETR_DEFAULT`; removes the `disconnect` vs rollback `throttle_norm` discrepancy; prevents GHST `Ch 9–16` boot hot-arming and mid-air hard-disarm on aux dropout.
  - *Forecloses:* Reading pre-projected stick/switch fields directly off `RcMuxSnapshot` or `GhstMuxSnapshot` without projecting through `RcMuxSnapshot::to_crsf_input(&map)`.
- **Option B:** Store `RcChannelMap` inside `McuRcEndpoint` / trackers (keeping derived fields on `RcMuxSnapshot`) and/or add `RcChannelMap` to `ParamBlock` (`BBPM` v3) now.
  - *Cost:* Higher (tracker/endpoint constructor churn + `BBPM` migration tests with no wire setter caller today).
  - *Blast radius:* Couples protocol state machines to vehicle policy and expands `ParamBlock` without a provisioning caller.
  - *Forecloses:* Stateless re-projection of captured raw `RcMuxSnapshot` values.
- **Adopter seam:** Callers project once through `RcMuxSnapshot::to_crsf_input(&map)` (converting GHST via `RcMuxSnapshot::from_ghst`); invalid maps fail at `RcChannelMap::new`, thresholds must not exceed the receiver's decoded high (`1808` on GHST `Ch 5–16`, `1811` on CRSF), and doing nothing fails to compile (`to_crsf_input` arity change).

### Decision 2: Rename `RcPhysicalBus` and `bbcore::param::RcReceiverMode` to wiring-topology names in lockstep

- **Option A (Recommended):** Rename `bbcrsf::RcPhysicalBus` variants to `GhstHalfDuplex`, `CrsfFullDuplex`, and `GhstHalfDuplexSwapped` (removing ARK `Pc6`/`Pc7` names) and rename `bbcore::param::RcReceiverMode` variants in lockstep (`Auto`, `GhstHalfDuplex`, `CrsfFullDuplex`, `GhstHalfDuplexSwapped`) while keeping wire bytes `0..=3` (`to_raw`/`from_raw`) and factory default `1` bit-exact. Keep `PC6`/`PC7` and `USART6` mappings solely in `firmware/bbpilot/src/bsp/ark_h7.rs`.
  - *Cost:* Small (~40 lines across `rc_link.rs`, `param.rs`, `rc.rs`, `ark_h7.rs`, `reflex_node.rs`, `param-store` spec, and docs).
  - *Blast radius:* Zero Flash compatibility impact; removes `RcReceiverMode` pin names left for `#52` by `#44`; 1:1 variant names in `rc.rs`.
  - *Forecloses:* Keeping pin suffixes in `bbcore::param`.
- **Option B:** Rename only `bbcrsf::RcPhysicalBus` and leave `bbcore::param::RcReceiverMode` (`GhstHalfDuplexPc6`, etc.) unchanged.
  - *Cost:* Slightly smaller (skips `param.rs` and `param-store/spec.md`, avoiding any merge overlap with `#44`).
  - *Blast radius:* Leaves ARK pin names in `bbcore::param` and asymmetric mapping in `rc.rs:114-121`.
  - *Forecloses:* Clearing `RcReceiverMode` boundary hits in `#52`.
- **Adopter seam:** Board BSPs map `RcPhysicalBus::{GhstHalfDuplex, CrsfFullDuplex, GhstHalfDuplexSwapped}` onto their own UART pins; existing Flash bytes `0..=3` decode identically.

### Decision 3: Move DMA RX ring size to `firmware/bbpilot` and lower `tools/boundary-baseline.txt`

- **Option A (Recommended):** Delete `RC_USART6_DMA_RING_BYTES` from `bbcrsf`, define `pub const USART6_DMA_RX_RING_BYTES: usize = 32;` directly in `firmware/bbpilot/src/bsp/ark_h7.rs:1480`, use a test-local `32`-byte constant in `rc_link.rs:2172-2238`, scrub remaining board/pin/peripheral comments in `crates/bbcrsf/src/`, and run `tools/check_boundary.sh --update` (dropping `crates/bbcrsf/src/{ghst.rs,lib.rs,rc_link.rs}` to `0`).
  - *Cost:* Trivial (~20 lines + baseline file update).
  - *Blast radius:* Zero runtime/ELF change; `bbcrsf` has zero board/pin/peripheral references.
  - *Forecloses:* Importing MCU DMA buffer sizing from `bbcrsf`.
- **Option B:** Rename `RC_USART6_DMA_RING_BYTES` to a generic constant inside `bbcrsf`.
  - *Cost:* Trivial, but violates `#52` scope ("The DMA ring size moves to the firmware").
  - *Blast radius:* Retains firmware hardware sizing policy in the protocol crate.
  - *Forecloses:* Complete separation of MCU DMA sizing from `bbcrsf`.
- **Adopter seam:** Each BSP owns its UART DMA ring constant (`USART6_DMA_RX_RING_BYTES` in `ark_h7.rs`).

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5.
- **Evidence level:** Verification is `modelled` (host unit/SITL/independent-oracle tests and `cargo-mutants`) and `compile-checked` (`firmware/bbpilot` ELF builds); physical radio hardware checks remain `measured` bench scope (#56).
- **Merge coordination with `#44`:** Both `#44` (M2 slot 1) and Decision 2 Option A touch `crates/bbcore/src/param.rs` (disjoint lines: `71-195` vs `695-796`) and `tools/boundary-baseline.txt`; trivial merge resolution if `#44` lands first.

## Migration Plan

1. Obtain proposal approval on `proposal.md`, `design.md`, and spec deltas at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Implement Decisions 1–3 across `bbcrsf`, `bbcore`, `firmware/bbpilot`, `bbsim`, docs, `tools/boundary-baseline.txt`, and `openspec/specs/{crsf-mux,param-store}/spec.md` with independent-oracle tests (including non-AETR TAER/custom switch mapping, invalid `RcChannelMap` rejection, and GHST `Ch 9–16` boot/dropout safety) and `cargo-mutants`.
3. Pass `task verify`, complete cross-provider review, archive `bbcrsf-api-52`, and wait on coordinator merge release. Rollback: `git revert` the squash commit.

## Open Questions

1. **Decision 1 (needs ruling):** Approve Option A (single projection via `RcMuxSnapshot::to_crsf_input(&map)` using `RcMuxSnapshot::from_ghst` for GHST, validated `RcChannelMap` with inclusive threshold semantics and GHST `Ch 9–16` fail-closed bank gating, firmware/SITL passing `&RcChannelMap::AETR_DEFAULT` directly at projection sites, no `BBPM` Flash schema change in `#52`)? **Recommended: Option A.**
2. **Decision 2 (needs ruling):** Approve Option A (rename `bbcore::param::RcReceiverMode` variants in lockstep with `bbcrsf::RcPhysicalBus`, keeping raw bytes `0..=3` unchanged) vs Option B (rename `bbcrsf::RcPhysicalBus` only)? **Recommended: Option A.**
3. **Decision 3 (needs ruling):** Approve Option A (move `USART6_DMA_RX_RING_BYTES = 32` to `ark_h7.rs` and drop `crates/bbcrsf/src/` boundary baseline to `0`)? **Recommended: Option A.**
