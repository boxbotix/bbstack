# Proposal: Simplify RC link layer (fixed default mode, bounded coalescing bridge, real timestamps, shared parsers/trackers)

Track: `design` (alters RC receiver bus-scan, snapshot coalescing, and link-stats freshness behaviour in safety-path files `crates/bbcrsf/src/{rc_link.rs,ghst.rs}`, `crates/bbcore/src/{mux.rs,param.rs}`, and `firmware/bbpilot/src/{rc.rs,main.rs,bsp/ark_h7.rs}`, and modifies capabilities `crsf-mux`, `param-store`, and `firmware-bsp`)
Addresses: #51
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a newly provisioned vehicle boots or loses its radio signal for more than one second while armed:** factory defaults lock the receiver port to the fixed single-wire primary radio protocol instead of scanning; existing boards with automatic scanning stored keep working, fresh boards need explicit automatic-scan provisioning for bench receiver swaps, and automatic scanning never unlocks or reconfigures the receiver port while armed or arming (restarting its timers cleanly on disarm so an armed fade leaves the port pinned for immediate reacquisition).
- **When the flight controller's main control loop stalls briefly (shorter than the radio timeout) while radio frames keep arriving — including rapid override-switch toggling or arm-disconnect-disarm bursts:** incoming frames reduce in arrival order across explicit safety roles derived from the command multiplexer with immediate slot reclamation and zero overflow disconnect, preserving the first arm-switch attempt after a clean low (same-tick or across ticks), ground failsafe latching after an idle arm and disconnect even if followed by a fresh disarm, continuous reception versus real signal gaps, launch-demand interruptions, and latest controls, so every next frame always fits and a brief stall never changes authority.
- **When radio link-health statistics stop arriving while stick frames continue (or all radio traffic stops):** the flight controller tracks the real receive time of both stick frames and link-health packets independently against protocol-derived timeouts everywhere in the command multiplexer so a link-health refresh cannot renew stale sticks or erase a prior link-health gap, dropping an armed radio-required vehicle into its domain failsafe action (level descent, braking, zero thrust, or ground disarm) or letting a healthy companion keep control on a radio-optional vehicle at exact expiry.
- **When either supported radio protocol sees corrupted bytes, clock rollback, or an invalid link-quality percentage:** both parsers share one internal sliding-window framing engine and both link trackers use one explicit three-state readiness machine that rejects out-of-range link quality before updating liveness or lock and emits one neutral disconnect on rollback when owed.

## Why

The RC link layer carries unnecessary queue and auto-scan machinery that turns transient hiccups into failsafes, fabricates timestamps, and duplicates parsers, trackers, and timeouts:
- `ParamBlock::ark_fpv_default()` (`param.rs:195`) defaults to `Auto`, and `usart6_rc_rx_task` (`ark_h7.rs:1678`) reconfigures `USART6` after 1 s of silence even while armed.
- Three near-identical 16-slot queues (`RcRxStep`, `RcPendingBridge`, `RcPendingDrain`, `rc_link.rs:380-606`) collapse to `link_quality == 0` on overflow, turning >16-frame consumer stalls shorter than `150 ms` into a failsafe or pre-launch disarm.
- `effective_crsf_frame_stamp` (`rc_link.rs:201-203`) fabricates `last_frame_us` (and `GhstLinkTracker` clamps `last_frame_us` at `ghst.rs:945`), coupling independent timeouts and hiding real receive times.
- `150_000 us` is duplicated across `mux.rs:6`, `rc_link.rs:36`, and `ghst.rs:68`, and the parsers (`parser.rs:219-330` vs `ghst.rs:574-674`) and trackers (`rc_link.rs:207-369` vs `ghst.rs:746-950`) diverge (including `GhstLinkTracker` updating `last_uplink_us` before rejecting `link_quality > 100` at `ghst.rs:889-895`).

## What Changes

- Default `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to fixed `RcReceiverMode::GhstHalfDuplexPc6` (`raw = 1`); preserve `Auto` (`raw = 0`) for legacy boards and Gate 2 swaps, storing an inhibit bit inside locked `RcSharedState` updated before every yield (including both `RC_MUX_WAKE` callbacks) so `USART6` never unlocks or reconfigures while armed/arm-staged, restarting scan timing on disarm without inventing a valid uplink.
- Replace the three 16-slot overflow queues (`RC_MAX_QUEUED_SNAPSHOTS`, `overflowed`, `invalidate_cached_channels`) with one role-derived bounded insertion-ordered reduction (`RcPendingBatch`, 34 explicit `CommandMux::update_crsf` effect roles, in-place unreferenced-slot reclamation, zero sequence tags, zero overflow disconnect) applied identically across DMA reads and drains.
- Remove `effective_crsf_frame_stamp` and `min(ch5_us, ls_us)` clamping: carry real `last_frame_us` and `last_link_stats_us` on `RcMuxSnapshot` (deriving `RcLinkStatsTimeout` from `protocol` in `to_crsf_input`), alias `bbcore` timeout constants in `bbcrsf`, and check both ages inclusively everywhere in `CommandMux` (including `has_effective_launch_demand` and cross-update continuity).
- Share one internal `SlidingFrameWindow<const MAX_LEN: usize>` across `CrsfParser`/`GhstParser` and one explicit 3-variant `LinkState<S>` across `CrsfLinkTracker`/`GhstLinkTracker`, unifying neutral rollback disconnect and pre-liveness `link_quality > 100` rejection.

Out of scope: changing `#31`/`#32` RC-loss or P4 failsafe policy, adding a runtime param-write CLI, or enabling `USART6` downlink telemetry TX (`M2.2`).

## Impact

- `crates/bbcore/src/{mux.rs,param.rs,lib.rs,mixer.rs,reflex.rs}`, `crates/bbcrsf/src/{lib.rs,parser.rs,ghst.rs,rc_link.rs}`, `firmware/bbpilot/src/{rc.rs,main.rs,bsp/ark_h7.rs}`, `crates/bbsim/src/reflex_node.rs`, `crates/bbnav/src/{mavlink.rs,trunk.rs}`, `docs/hardware/bench-wiring.md`, `docs/architecture/control-mux-and-protocols.md`, `openspec/specs/{crsf-mux,param-store,firmware-bsp}/spec.md`. No gate files touched.
