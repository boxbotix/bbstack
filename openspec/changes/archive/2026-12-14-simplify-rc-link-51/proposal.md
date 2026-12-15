# Proposal: Simplify RC link layer (fixed default mode, direct decode-to-mux sink, real timestamps, shared parsers/trackers)

Track: `design` (alters RC receiver bus-scan, snapshot delivery, and link-stats freshness behaviour in safety-path files `crates/bbcrsf/src/{rc_link.rs,ghst.rs}`, `crates/bbcore/src/{mux.rs,param.rs}`, and `firmware/bbpilot/src/{rc.rs,main.rs,bsp/ark_h7.rs}`, and modifies capabilities `crsf-mux`, `param-store`, `firmware-bsp`, and `sitl-physics`)
Addresses: #51
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by: coby (2026-12-14) sha256:f41c47b824f6

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a newly provisioned vehicle boots or loses its radio signal for more than one second while armed:** factory defaults lock the receiver port to the fixed single-wire primary radio protocol instead of scanning; existing boards with automatic scanning stored keep working, fresh boards need explicit automatic-scan provisioning for bench receiver swaps, and automatic scanning never unlocks or reconfigures the receiver port while armed or arming (restarting its timers cleanly on disarm so an armed fade leaves the port pinned for immediate reacquisition).
- **When a gapless burst of many radio frames arrives before the next control step (including seventeen or more frames in a row):** instead of buffering snapshots in a fixed-slot queue that collapses to a disconnect on overflow (or maintaining a separate summary reducer), every decoded radio snapshot is applied directly to the command multiplexer in arrival order as it is decoded, so the vehicle follows the frames actually received with zero overflow disconnect and no change in authority on normal schedules; approving also accepts retiring the summary-flag wording in favor of direct delivery and landing all four simplifications together in this single change.
- **When radio link-health statistics stop arriving while stick frames continue (or all radio traffic stops):** the flight controller tracks the real receive time of both stick frames and link-health packets independently against protocol-derived timeouts everywhere in the command multiplexer so a link-health refresh cannot renew stale sticks or erase a prior link-health gap, dropping an armed radio-required vehicle into its domain failsafe action (level descent, braking, zero thrust, or ground disarm) or letting a healthy companion keep control on a radio-optional vehicle at exact expiry.
- **When either supported radio protocol sees corrupted bytes, clock rollback, or an invalid link-quality percentage:** both parsers share one internal sliding-window framing engine and both link trackers use one explicit three-state readiness machine that rejects out-of-range link quality before updating liveness or lock and emits one neutral disconnect on rollback when owed.

## Why

The RC link layer carries unnecessary queue and auto-scan machinery that turns transient bursts into disconnects, fabricates timestamps, and duplicates parsers, trackers, and timeouts:
- `ParamBlock::ark_fpv_default()` (`param.rs:195`) defaults to `Auto`, and `usart6_rc_rx_task` (`ark_h7.rs:1678`) reconfigures `USART6` after 1 s of silence even while armed.
- Three near-identical 16-slot queues (`RcRxStep`, `RcPendingBridge`, `RcPendingDrain`, `rc_link.rs:380-606`) collapse to `link_quality == 0` on overflow; as shown in `design.md` § Round-limit read, no separate reducer matches `CommandMux::update_crsf` cleanly, whereas applying each decoded snapshot directly to `CommandMux` deletes the entire queue/overflow machinery.
- `effective_crsf_frame_stamp` (`rc_link.rs:201-203`) fabricates `last_frame_us` (and `GhstLinkTracker` clamps `last_frame_us` at `ghst.rs:945`), coupling independent timeouts and hiding real receive times.
- `150_000 us` is duplicated across `mux.rs:6`, `rc_link.rs:36`, and `ghst.rs:68`, and the parsers (`parser.rs:219-330` vs `ghst.rs:574-674`) and trackers (`rc_link.rs:207-369` vs `ghst.rs:746-950`) diverge (including `GhstLinkTracker` updating `last_uplink_us` before rejecting `link_quality > 100` at `ghst.rs:889-895`).

## What Changes

- Default `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to fixed `RcReceiverMode::GhstHalfDuplexPc6` (`raw = 1`); preserve `Auto` (`raw = 0`) for legacy boards and Gate 2 swaps, inhibiting `Auto` unlock/reconfiguration inside locked `RcSharedState` whenever `mux.is_armed()` or board/latch arm state is active, restarting scan timing on disarm without inventing a valid uplink.
- Delete `RcPendingBridge`, `RcPendingDrain`, `RC_MAX_QUEUED_SNAPSHOTS`, `overflowed`, and `invalidate_cached_channels()` (architect R2): pass a caller-supplied snapshot sink into `McuRcEndpoint::ingest_rx_bytes`, move `CommandMux` into `RcSharedState` (`ThreadModeRawMutex`, installed before `spawn_rc_receiver`), and apply every decoded snapshot directly to `CommandMux::update_crsf` in arrival order in both `firmware/bbpilot` and `bbsim::VirtualReflexNode`.
- Remove `effective_crsf_frame_stamp` and `min(ch5_us, ls_us)` clamping: carry real `last_frame_us` and `last_link_stats_us` on `RcMuxSnapshot` (deriving `RcLinkStatsTimeout` from `protocol` in `to_crsf_input`), alias `bbcore` timeout constants in `bbcrsf`, and check both ages inclusively everywhere in `CommandMux` (including `has_effective_launch_demand` and cross-update continuity).
- Share one internal `SlidingFrameWindow<const MAX_LEN: usize>` across `CrsfParser`/`GhstParser` and one explicit 3-variant `LinkState<S>` across `CrsfLinkTracker`/`GhstLinkTracker`, unifying neutral rollback disconnect and pre-liveness `link_quality > 100` rejection.

Out of scope: changing `#31`/`#32` RC-loss or P4 failsafe policy, adding a runtime param-write CLI, or enabling `USART6` downlink telemetry TX (`M2.2`).

## Impact

- `crates/bbcore/src/{mux.rs,param.rs,lib.rs,mixer.rs,reflex.rs}`, `crates/bbcrsf/src/{lib.rs,parser.rs,ghst.rs,rc_link.rs}`, `firmware/bbpilot/src/{rc.rs,main.rs,bsp/ark_h7.rs}`, `crates/bbsim/src/reflex_node.rs`, `crates/bbnav/src/{mavlink.rs,trunk.rs}`, `docs/hardware/bench-wiring.md`, `docs/architecture/control-mux-and-protocols.md`, `openspec/specs/{crsf-mux,param-store,firmware-bsp,sitl-physics}/spec.md`. No gate files touched.
