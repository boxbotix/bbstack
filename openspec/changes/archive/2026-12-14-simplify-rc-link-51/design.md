# Design: Simplify RC link layer

## Context

- `crates/bbcore/src/param.rs:73-114,187-199`: `RcReceiverMode` defaults to `Auto` (`0`); `GhstHalfDuplexPc6` (`1`), `CrsfFullDuplexPc6Pc7` (`2`), `GhstHalfDuplexPc7` (`3`). `save_params_if_changed` (`ark_h7.rs:1794`, `lucid_h7.rs:109`) has zero CLI/wire callers.
- `firmware/bbpilot/Cargo.toml:15-18`, `firmware/bbpilot/src/bsp/ark_h7.rs:1556-1687`, `firmware/bbpilot/src/main.rs:130,150-170,195-232`, `firmware/bbpilot/src/rc.rs:40-179`: single `executor-thread` cooperative executor; `ArkUsart6RcBus::reconfigure` uses `OpenDrainPullUp` in all 3 modes (`:1590`) and `usart6_rc_rx_task` unconditionally calls `poll_rc_bus_switch` (`:1678`). `CommandMux` lives on `main`'s stack (`:170`) while `RC_STATE` uses `CriticalSectionRawMutex` (`rc.rs:56`).
- `crates/bbcrsf/Cargo.toml:10`, `crates/bbcrsf/src/rc_link.rs:36-49,201-606,709-755`, `crates/bbcrsf/src/ghst.rs:68,574-674,746-950`, `crates/bbcrsf/src/parser.rs:219-330`: `bbcrsf` already depends on `bbcore`, yet duplicates `150_000 us` (`mux.rs:6`, `rc_link.rs:36`, `ghst.rs:68`). `RcRxStep`, `RcPendingDrain`, and `RcPendingBridge` duplicate `[RcMuxSnapshot; 16]` overflow queues (`invalidate_cached_channels` at `rc_link.rs:278,709`, `ghst.rs:840`). `effective_crsf_frame_stamp` (`rc_link.rs:201`) fabricates `last_frame_us`; `GhstLinkTracker` clamps `ch5_us.min(ls_us)` (`ghst.rs:945`) and rejects `lq > 100` (`:891-895`) after `last_uplink_us` (`:889`).
- `crates/bbcore/src/mux.rs:6,44-64,1047-1109,1183-1197,1245-1337,1406-1435`, `crates/bbcore/src/reflex.rs:16-29`, `crates/bbsim/src/reflex_node.rs:51-52,180-203,372-391`: `CrsfInput` carries only `last_frame_us`; `reflex.rs:23` is the sole production caller of `update_crsf`. `git log -S` confirms `a34e0ba` (#8/#27) added `RC_AUTO_SCAN_DWELL_US`, `RcPendingBridge`, and `effective_crsf_frame_stamp`, and `cf9f7d4` (#47/#96) wired `bbsim`. Bench evidence (#56) confirms Ghost Átto (`PC6`, 55.5 Hz) is primary and stops UART frames on RF loss.

## Goals / Non-Goals

- **Goals:** Default factory config to fixed `GhstHalfDuplexPc6` and guarantee `USART6` never unlocks or reconfigures while armed/arm-staged; delete the 16-slot pending bridge/overflow queues by applying each decoded RC snapshot directly to `CommandMux::update_crsf` in arrival order (architect R2); report real channel and link-stats timestamps with inclusive mux enforcement from single-source `bbcore` constants; consolidate duplicated parser framing and implicit tracker state into an explicit 3-state enum.
- **Non-Goals:** Altering `#31`/`#32` RC-loss or P4 failsafe rules, adding a param-provisioning CLI/wire command, or enabling `USART6` downlink telemetry TX (`M2.2`).

## Decisions

### Decision 1: Default `RcReceiverMode` to fixed `GhstHalfDuplexPc6` and gate `Auto` scanning inside locked `RcSharedState`

- **Option A (Recommended, passed judge rulings):** Set `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to `RcReceiverMode::GhstHalfDuplexPc6` (`raw = 1`). Preserve stored `raw = 0` as `Auto` for legacy boards and Gate 2 swaps (fresh fixed boards need explicit `Auto` provisioning for Gate 2). Under Decision 2's R2, `CommandMux` lives inside locked `RcSharedState`, so `poll_rc_bus_switch` checks `guard.mux.is_armed() || guard.board_arm_inhibit` directly under the same lock (`main.rs` publishes `board.is_armed() || !matches!(board.arm_latch_state(), ArmLatchState::Disarmed)` before yielding on every path including both `RC_MUX_WAKE` callbacks). `McuRcEndpoint::poll_bus_switch(now_us, inhibited)` inhibits unlock and switching while `inhibited` (and through synchronous `rc_bus.reconfigure`) and restarts dwell/unlock anchors on disarm without inventing a valid `last_valid_uplink_us`.
  - *Cost:* Small (~25 lines across `param.rs`, `rc_link.rs`, `rc.rs`, `main.rs`, `ark_h7.rs`).
  - *Blast radius:* Newly formatted boards never scan; legacy `BBPM` byte `40 == 0` boards stay in `Auto` while pinned across armed fades.
  - *Forecloses:* Nothing; fixed mode is default and `Auto` remains available disarmed-only.
- **Option B:** Remove `Auto` scanning completely (map legacy raw `0` to `GhstHalfDuplexPc6`, delete `poll_bus_switch` and runtime `USART6` reconfiguration).
  - *Cost:* Medium (deletes ~130 lines, updates `firmware-bsp`/`param-store` specs and Gate 2 docs).
  - *Blast radius:* Prevents zero-reflash Ghost <-> ELRS bench swaps while no provisioning CLI exists.
  - *Forecloses:* Bench Gate 2 hot-swapping until provisioning tooling lands.
- **Adopter seam:** `ParamBlock::ark_fpv_default()` selects fixed `GhstHalfDuplexPc6` (fresh boards running Gate 2 or ELRS need explicit `Auto` or `CrsfFullDuplexPc6Pc7`); `poll_bus_switch(now_us, inhibited)` receives live armed/arm-staging state before any yield.

### Decision 2: Delete the pending bridge and apply each decoded RC snapshot directly to `CommandMux::update_crsf` (Architect R2)

- **Option A — Architect R2 (Recommended):** Delete `RcPendingBridge`, `RcPendingDrain`, `RC_MAX_QUEUED_SNAPSHOTS`, `overflowed`, and `invalidate_cached_channels()` (`rc_link.rs:278-282,380-606,709-712`, `ghst.rs:840-843`). Change `McuRcEndpoint::ingest_rx_bytes` to accept a caller-supplied sink (`on_snapshot: impl FnMut(RcMuxSnapshot)`) and invoke it in wire arrival order for every decoded snapshot, returning a small `RcRxStep` summary (`valid_uplink_frames`, `decode_errors`, `last_snapshot`, `saw_disconnect`, zero array). Move `CommandMux` from `main`'s stack into `RcSharedState` behind `ThreadModeRawMutex` (installed before `spawn_rc_receiver` so no `.await` precedes mux install, avoiding interrupt masking across `CommandMux::step` since both `main` and `usart6_rc_rx_task` run in thread mode on `executor-thread`). Both `firmware/bbpilot/src/rc.rs` and `bbsim::VirtualReflexNode::feed_rc_bytes` apply every decoded snapshot directly through the shared `RcMuxSnapshot::to_crsf_input` -> `CommandMux::update_crsf` sink; `poll_rc_bus_switch` (disarmed only) applies a bus-reset disconnect directly to `guard.mux`; `bbcore::reflex::step_inputs` keeps applying the newest companion command and calling `CommandMux::step(now_us)` once.
  - *Cost:* Net deletion of ~260 lines and zero new reducer state machine; updates `main.rs`, `rc.rs`, `reflex_node.rs`, and ~36 `rc_link.rs` test call sites to pass a sink.
  - *Blast radius:* Identical to base on every non-overflowing schedule by construction; on gapless `>= 17`-frame bursts, applies the real received frames instead of collapsing to a disconnect; SITL tests touching `mux_mut()` between `feed_rc_bytes` and `step_1khz` see RC applied at `feed_rc_bytes`.
  - *Forecloses:* Batching or reducing RC between decode and `CommandMux` (three reducer shapes rejected in judge rulings `-7715336652`, `-7716057693`, `-7716374101`).
- **Option B — Architect R1:** Leave the 16-slot FIFO bridge as on base (optionally folding the three copies into one 16-slot FIFO) and land Decisions 1, 3, and 4 here, moving bridge removal to a separate issue.
  - *Cost:* Zero firmware-lock churn (or ~150 lines folded).
  - *Blast radius:* Zero behavioral change on bursts; keeps `overflowed` disconnect and `invalidate_cached_channels`.
  - *Forecloses:* Removing the overflow disconnect in `#51`.
- **Adopter seam:** `McuRcEndpoint::ingest_rx_bytes` takes `on_snapshot: impl FnMut(RcMuxSnapshot)`; firmware must install `CommandMux` into `RcSharedState` before `spawn_rc_receiver` (`main.rs:151-170`); `RcSharedState` uses `ThreadModeRawMutex` (thread-mode tasks only).

### Decision 3: Real timestamps and explicit inclusive mux freshness enforcement from single-source `bbcore` constants

- **Option A (Recommended, passed judge rulings):** Move `CRSF_LINK_STATS_TIMEOUT_US` (`300_000 us`) beside `CRSF_TIMEOUT_US` (`150_000 us`) in `bbcore::mux` and alias them in `bbcrsf` (`CRSF_RC_TIMEOUT_US`, `GHST_TIMEOUT_US`, `CRSF_LINK_STATS_TIMEOUT_US`). Remove `effective_crsf_frame_stamp` (`rc_link.rs:201`) and `ch5_us.min(ls_us)` (`ghst.rs:945`). Carry real `last_frame_us` and `last_link_stats_us` on `RcMuxSnapshot` and `GhstMuxSnapshot` (no duplicate timeout field on `RcMuxSnapshot`); carry `last_frame_us`, `last_link_stats_us`, and `link_stats_timeout: RcLinkStatsTimeout` (`Standard150Ms` | `Crsf300Ms`) on `CrsfInput`, deriving `link_stats_timeout` from `RcMuxSnapshot.protocol` inside `to_crsf_input()`. Check both ages inclusively (`<=`) everywhere in `CommandMux` (`update_crsf`, `step`, `request_network_arm`, `has_fresh_rc_launch_demand`, `has_effective_launch_demand`, and cross-update continuity on both clocks): the newer stamp advances `eval_now_us` only, so a stats refresh cannot renew stale sticks or erase a prior stats gap. No polling hook; preserves `#31`/`#32` Required/Optional and pre-/post-launch behavior on expiry.
  - *Cost:* Updates ~35 internal `CrsfInput` test literals (`bbcore`, `bbcrsf`, `bbnav`); one production converter (`to_crsf_input`).
  - *Blast radius:* Exact microsecond expiry on both clocks even during UART silence, with real timestamps for diagnostics.
  - *Forecloses:* Single-timestamp `CrsfInput` coupled to an external `poll_timeout` hook.
- **Option B:** Keep `CrsfInput` single-timestamp and add `McuRcEndpoint::poll_timeout(now_us)` on every `1 kHz` tick.
  - *Cost:* Zero test literal churn; adds polling wiring in `bbpilot` and `bbsim`.
  - *Blast radius:* Splits freshness across two layers; omitting `poll_timeout` silently loses expiry on silence.
  - *Forecloses:* Self-contained freshness enforcement in `CommandMux::step(now_us)`.
- **Adopter seam:** Every `CrsfInput` supplies real `last_frame_us`, `last_link_stats_us`, and `link_stats_timeout` (`RcMuxSnapshot::to_crsf_input` derives timeout from `protocol`).

### Decision 4: Shared internal sliding-window parser engine and explicit 3-state `LinkState<S>`

- **Option A (Recommended, passed judge rulings):** Extract `pub(crate)` `SlidingFrameWindow<const MAX_LEN: usize>` sharing length validation, DVB-S2 CRC-8 check, and single-byte sliding recovery with typed sync/decode/error handling in `CrsfParser` and `GhstParser`. Replace scattered `Option<u64>` fields + `consumer_has_healthy_snapshot` in `CrsfLinkTracker` and `GhstLinkTracker` with `pub(crate)` 3-variant `LinkState<S>`: `WaitingForLinkStats { disconnect_owed }`, `LinkHealthyAwaitingChannels { stats, stats_us, disconnect_owed }`, and `Ready { stats, stats_us, channels_us }` (no second ready flag; GHST aux ages stay local). Reject `link_quality > 100` before `last_uplink_us`/lock in both trackers, emit one neutral disconnect on rollback when owed, and keep existing typed public parser/tracker structs.
  - *Cost:* Internal refactor of `crates/bbcrsf/src/{parser.rs,ghst.rs,rc_link.rs}`.
  - *Blast radius:* Eliminates invalid tracker states and CRSF/GHST rollback and `lq > 100` drift.
  - *Forecloses:* Replacing typed public trackers with one untyped enum.
- **Option B:** Merge `CrsfLinkTracker` and `GhstLinkTracker` into one public `RcLinkTracker` while leaving parsers duplicated.
  - *Cost:* Breaks direct tracker callers/tests without deduplicating framing.
  - *Blast radius:* Higher churn for less simplification.
  - *Forecloses:* Clean per-protocol tracker modules.
- **Adopter seam:** Public parser/tracker types stay drop-in except `GhstMuxSnapshot` gaining `last_link_stats_us` and `GhstLinkTracker` rejecting `lq > 100` before advancing `last_uplink_us`.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5.
- **Evidence level:** Validation is `modelled` (host unit/SITL/independent-oracle tests and `cargo-mutants`) and `compile-checked` (`bsp-ark-h7` and `bsp-lucid-h7` ELFs); live STM32H743 fade, `ThreadModeRawMutex` contention, and high-rate CRSF stress checks remain `M1b` (#56) `measured` follow-up.
- **Firmware safety-path glue:** Moving `CommandMux` into `RcSharedState` touches `firmware/bbpilot/src/{rc.rs,main.rs}` (not host-executed); mitigated by sharing the exact sink -> `update_crsf` -> `step_inputs` path in `bbsim::VirtualReflexNode` and installing `CommandMux` before `spawn_rc_receiver`.

## Migration Plan

1. Obtain owner approval on `proposal.md`, `design.md` (including the 3 owner rulings in § Round-limit read § 3), and spec deltas at the new `ateam state spec-queue` digest, clearing Task 1's hold.
2. Implement Decisions 1–4 (with R2 direct sink) across `bbcore`, `bbcrsf`, `firmware/bbpilot`, `bbsim`, `bbnav` tests, docs, and `openspec/specs/{crsf-mux,param-store,firmware-bsp,sitl-physics}/spec.md` with independent-oracle tests and `cargo-mutants`.
3. Pass `task verify`, complete cross-provider review, archive `simplify-rc-link-51`, and wait on coordinator merge release. Rollback: `git revert` the squash commit.

## Open Questions

Decisions 1, 3, and 4 passed across judge rulings `PR #145#issuecomment-7715336652`, `-7716057693`, and `-7716374101` (`codex` `gpt-6.3-astra` `medium`), and the outside architect's `## Round-limit read` below (`claude` `claude-fable-5-2` `high`) recommends **R2** (direct decode-to-mux sink, no bridge or reducer) for Decision 2. **Owner approval at the current digest settles the three owner rulings in `## Round-limit read` § 3** (Recommended on all three): (1) under a gapless flood of `>= 17` frames, follow the received frames under R2 instead of collapsing to a disconnect; (2) treat `#51`'s queue scope as "no overflow disconnect" via R2 rather than a coalescing reducer; (3) land Decisions 1, 3, and 4 together with R2 in one change (alternative: R1 + follow-up issue). `Hold: OPEN-Q proposal awaits owner approval` stays open until the owner approves this digest.

## Round-limit read

Outside design read after three judge rulings of No (`PR #145#issuecomment-7715336652`, `-7716057693`, `-7716374101`). Not a review: it carries no verdict and rules on nothing. Architect: `claude`, `claude-fable-5-2`, `high`. Implementer: `gemini`, `gemini-4-neon`, `high`. Rejecting judge: `codex`, `gpt-6.3-astra`, `medium`. Read at head `8d00745`, base `c49efd1`; the base-to-head diff is this change's six documents and no code. Every `file:line` below was opened in this run. No code, build, test or bench was run. Once the owner names an option in § 3, the developer run rewrites Decision 2, the second proposal bullet, tasks 3 and 4 and the `crsf-mux` and `firmware-bsp` deltas; the changed digest needs a fresh approval.

### 1. Do the open findings share a mechanism? Yes.

All three rulings pass Decisions 1, 3 and 4 and reject only Decision 2. Each rejection is a trace on which a summary of the snapshot stream, computed outside `CommandMux`, differs from feeding every snapshot to `update_crsf`:
- Ruling 1, `[clean low, arm raised, arm idle]`: the rejected attempt consumes the latch (`crates/bbcore/src/mux.rs:1299-1313`), and latest-only reads a `155 ms` gap that the frames in between disprove (`mux.rs:1269-1288`).
- Ruling 2, 13 alternating override frames: every frame changes which candidate `step` selects (`mux.rs:1431-1434`), so no fixed slot count holds them.
- Ruling 3, override `off, on, off, off`: the dropped `on` frame is the one that clamps companion launch dwell (`mux.rs:1273-1280,1316-1331`), so the replay latches `has_launched` early and a later loss picks airborne descent over ground disarm (`mux.rs:1256-1260`).
- The shared mechanism is a second implementation of `update_crsf`. That function reads mux state a reducer in `bbcrsf` cannot see: domain and policy (`mux.rs:862-863`, used at `:1256,1279,1290`), `last_step_us` (`:1247`), the previous frame and its stamp (`:1270,1275`), `armed`, `seen_clean_disarm`, `has_launched`, `pending_ground_rc_loss_p4` (`:1256-1257,1296,1299`) and companion freshness and dwell (`:1298,1322,1328`). Decision 2 compensates by tracking all three domains at once and exporting a classifier from `bbcore` (`tasks.md:8`). Each round added roles for the last trace; nothing bounds the next one.

### 2. Is that mechanism needed? No, on the evidence opened.

The reducer exists only to remove the 16-slot overflow disconnect (`crates/bbcrsf/src/rc_link.rs:447-461,542-553`). Overflow needs more than 16 snapshots between two drains, and the firmware cannot produce the stall #51 describes:
- One cooperative executor runs everything: `executor-thread` only (`firmware/bbpilot/Cargo.toml:15`), `main` and the RC task are ordinary tasks (`firmware/bbpilot/src/main.rs:130`, `firmware/bbpilot/src/bsp/ark_h7.rs:1646`).
- Every push wakes `main` (`firmware/bbpilot/src/rc.rs:175-177`) and every `main` poll drains (`mux.rs:1645-1660`; `main.rs:203,211,228`).
- So when `main` stalls, the RC task is not polled either. Bytes wait in the 32-byte DMA ring (`rc_link.rs:614`), which overruns into the UART error path and a parser reset (`ark_h7.rs:1668-1673`; `rc_link.rs:717-721`), and the `25 ms` watchdog resets the MCU long before `150 ms` (`firmware/bbpilot/src/bsp/mod.rs:32`; `main.rs:193,232`).
- What remains is 17 snapshots from one RC-task poll, which needs 17 frames with no gap long enough for `read` to pend (`embassy-stm32-0.6.0/src/usart/ringbuffered.rs:229-248`): at least 170 gapless bytes, against one 14-byte frame every `18 ms` measured on the primary receiver (#56).
- Not verified: the executor's run-queue order (`embassy-executor` 0.10 not opened) and the RC task's time per iteration (not measured); this claim rests on both, and the high-rate 2-wire receiver stress check is still open on #56. SITL can exceed 16 only by calling `feed_rc_bytes` repeatedly before `step_1khz` (`crates/bbsim/src/reflex_node.rs:180-183,197`), a harness pattern with no firmware counterpart.

### 3. Simplest design that is never worse than base

- **R1: leave the bridge as it is on base.** Drop Decision 2 from this change; optionally fold the three copies into one FIFO type with the same 16 slots and the same overflow. *Cost:* none, or about 150 lines removed. *Blast radius:* none; identical to base on every trace by construction. *Forecloses:* nothing, but the overflow disconnect and `invalidate_cached_channels` stay, and #51's stall line is closed by the argument in § 2 plus a test, not by code. *Adopter seam:* none.
- **R2 (recommended): no bridge; apply each snapshot to the mux where it is decoded.** This is ruling 3's replacement text. The bridge exists only because the mux lives on `main`'s stack (`main.rs:170`) while snapshots are decoded in another task (`ark_h7.rs:1666`). `ingest_rx_bytes` hands each snapshot to a caller-supplied sink; firmware and SITL both pass `update_crsf`; `step_inputs` keeps the companion command and the step. Base already applies the whole queue before the command and the step (`crates/bbcore/src/reflex.rs:22-28`), `reflex.rs:23` is the only production caller of `update_crsf`, and no firmware code calls `request_network_arm`, so the mux sees the same calls in the same order on every schedule that does not overflow; where base overflows, R2 applies the real frames. *Cost:* deletes `RcPendingBridge`, `RcPendingDrain`, the overflow flags and `invalidate_cached_channels` (`rc_link.rs:278-282,380-606,709-712`; `crates/bbcrsf/src/ghst.rs:839-842`) and adds no state machine; `CommandMux` moves from `main`'s stack into the locked `RcSharedState` (`rc.rs:40-57`), so `main.rs:203,211,228,250` take the lock; 36 test uses of `.snapshots()` in `rc_link.rs` move to a collecting sink. *Blast radius:* firmware glue on the safety path that host tests do not compile, so the ordering must live in the shared sink API that `bbsim` also runs. *Forecloses:* inspecting or batching RC between decode and mux, and any reducer (three shapes rejected; ruling 3's trace is a regression against base). *Adopter seam:* (a) the mux must be installed in the shared state before the first await after `spawn_rc_receiver` (`main.rs:151-170`, none today); (b) the lock masks interrupts (`Cargo.toml:11`; `rc.rs:56`) and would now cover the command and step at `1 kHz`, duration unmeasured, and `ThreadModeRawMutex` (`embassy-sync-0.8.0/src/blocking_mutex/raw.rs:103`) fits two thread-mode tasks; (c) SITL tests that touch `mux_mut()` between `feed_rc_bytes` and `step_1khz` (`reflex_node.rs:124,378,389`) see RC applied earlier; (d) Decision 1's inhibit can read `mux.is_armed()` under the same lock, leaving only board state to publish.

Needs an owner ruling:
1. **Gapless flood of 17 or more frames.** Base collapses it to a disconnect: a radio-required vehicle disarms before launch or runs its failsafe action after launch, and needs a fresh clean arm cycle (`rc_link.rs:376-379`; `mux.rs:1255-1267`). Under R2 the vehicle follows the frames actually received. Recommended: R2's behaviour.
2. **#51's scope line "latest-snapshot plus a latched disarm-edge flag"** is the shape ruling 1 rejected. Recommended: reword it to "no overflow disconnect" so the next revision is not pulled back to coalescing.
3. **One change or two.** Recommended: keep one change with R2; the alternative lands Decisions 1, 3 and 4 with R1 and moves the bridge to its own issue.
