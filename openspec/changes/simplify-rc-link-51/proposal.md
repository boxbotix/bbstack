# Proposal: Simplify RC link layer (fixed default mode, O(1) pending bridge, real timestamps, shared parsers/trackers)

Track: `design` (alters RC receiver bus-scan, snapshot coalescing, and link-stats freshness behaviour in safety-path files `crates/bbcrsf/src/{rc_link.rs,ghst.rs}`, `crates/bbcore/src/{mux.rs,param.rs}`, and `firmware/bbpilot/src/{rc.rs,main.rs,bsp/ark_h7.rs}`, and modifies capabilities `crsf-mux`, `param-store`, and `firmware-bsp`)
Addresses: #51
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a newly provisioned vehicle boots or loses its radio signal for more than one second while armed:** factory defaults lock the receiver port to the fixed single-wire primary radio protocol instead of scanning; if automatic scanning is explicitly configured for bench receiver swaps, it runs only while disarmed and never reconfigures the receiver port while armed or arming, so an armed vehicle keeps its receiver port pinned across a radio fade and regains manual control immediately when signal returns without a scan delay.
- **When the flight controller's main control loop stalls briefly (shorter than the radio link timeout) while radio frames keep arriving:** instead of overflowing a fixed queue and dropping the vehicle into failsafe or disarming on the ground, incoming frames coalesce to the latest stick snapshot while still preserving any radio disconnect or pilot disarm-switch edge in arrival order, so a brief loop pause neither changes control authority nor stops motors, while a pilot disarm flick still disarms immediately.
- **When radio link-health statistics stop arriving while stick frames continue (or all radio traffic stops):** the vehicle tracks the real receive time of both stick frames and link-health packets independently against their respective timeouts (instead of shifting the logged stick timestamp backward), dropping an armed radio-required vehicle into its domain failsafe action (level descent for a quadcopter, braking for a rover, zero thrust for a boat, or immediate disarm on the ground) or letting a healthy companion keep control on a radio-optional vehicle at the exact expiry boundary.
- **When either supported radio protocol encounters corrupted bytes, clock rollback, or an invalid link-quality percentage:** both radio parsers and link trackers follow one shared framing and explicit readiness state machine, rejecting out-of-range link quality before updating link liveness so malformed frames cannot bridge a signal gap or leave an armed vehicle holding stale control authority.

## Why

The RC link layer carries unnecessary queue and auto-scan machinery that turns transient hiccups into failsafes, fabricates timestamps, and duplicates parsers, trackers, and timeouts:
- `ParamBlock::ark_fpv_default()` (`param.rs:195`) defaults to `Auto`, and `usart6_rc_rx_task` (`ark_h7.rs:1678`) reconfigures `USART6` after 1 s of silence even while armed, adding scan delay on reacquisition.
- Three near-identical 16-slot queues (`RcRxStep`, `RcPendingBridge`, `RcPendingDrain`, `rc_link.rs:380-606`) collapse to a `link_quality == 0` snapshot on overflow, turning a >16-frame consumer stall shorter than the 150 ms timeout into a failsafe or pre-launch disarm.
- `effective_crsf_frame_stamp` (`rc_link.rs:201-203`) fabricates `last_frame_us` (and `GhstLinkTracker` min-clamps `last_frame_us` at `ghst.rs:945`), coupling independent timeouts and obscuring true receive times.
- `150_000 us` is duplicated across `mux.rs:6`, `rc_link.rs:36`, and `ghst.rs:68`, and the two parsers (`parser.rs:219-330` vs `ghst.rs:574-674`) and two trackers (`rc_link.rs:207-369` vs `ghst.rs:746-950`) diverge subtly (including `GhstLinkTracker` updating `last_uplink_us` before rejecting `link_quality > 100` at `ghst.rs:889-895`).

## What Changes

- Default `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to fixed `RcReceiverMode::GhstHalfDuplexPc6` (`raw = 1`); keep `Auto` (`raw = 0`) for `BBPM` v1/v2 compatibility and bench pigtail swaps, gated by `!armed` (both `CommandMux` and hardware arm latch) so `USART6` is never reconfigured while armed.
- Replace the three 16-slot overflow queues (`RC_MAX_QUEUED_SNAPSHOTS`, `overflowed`, `invalidate_cached_channels`) with one O(1) coalescing batch (latest snapshot plus latched disconnect and disarm edges in arrival order, <= 3 snapshots, zero overflow).
- Remove `effective_crsf_frame_stamp` and `min(ch5_us, ls_us)` clamping: carry real `last_frame_us` and `last_link_stats_us` plus typed `RcLinkStatsTimeout` (`Standard150Ms` / `Crsf300Ms`) on `RcMuxSnapshot` and `CrsfInput`, enforced explicitly in `CommandMux` from single-source timeout constants in `bbcore`.
- Share one internal sliding-window frame buffer across `CrsfParser`/`GhstParser` and one explicit 3-variant `LinkState<S>` across `CrsfLinkTracker`/`GhstLinkTracker`, aligning rollback and pre-liveness `link_quality > 100` rejection.

Out of scope: changing `#31`/`#32` RC-loss or P4 failsafe policy, adding a runtime param-write CLI, or enabling `USART6` downlink telemetry TX (`M2.2`).

## Impact

- `crates/bbcore/src/{mux.rs,param.rs,lib.rs,mixer.rs,reflex.rs}`, `crates/bbcrsf/src/{lib.rs,parser.rs,ghst.rs,rc_link.rs}`, `firmware/bbpilot/src/{rc.rs,main.rs,bsp/ark_h7.rs}`, `crates/bbsim/src/reflex_node.rs`, `crates/bbnav/src/{mavlink.rs,trunk.rs}`, `docs/hardware/bench-wiring.md`, `docs/architecture/control-mux-and-protocols.md`, `openspec/specs/{crsf-mux,param-store,firmware-bsp}/spec.md`. No gate files touched.
