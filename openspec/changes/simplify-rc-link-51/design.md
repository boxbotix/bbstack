# Design: Simplify RC link layer

## Context

- `crates/bbcore/src/param.rs:73-114,187-199`: `RcReceiverMode` defaults to `Auto` (`0`); `GhstHalfDuplexPc6` (`1`), `CrsfFullDuplexPc6Pc7` (`2`), `GhstHalfDuplexPc7` (`3`). `ParamBlock::ark_fpv_default()` sets `rc_receiver_mode: RcReceiverMode::Auto`. `save_params_if_changed` (`ark_h7.rs:1794`, `lucid_h7.rs:109`) has zero CLI/wire callers today.
- `firmware/bbpilot/src/bsp/ark_h7.rs:1556-1687`: `ArkUsart6RcBus::reconfigure` sets `OutputConfig::OpenDrainPullUp` in all 3 modes (including `CrsfFullDuplexPc6Pc7` at `:1590`, dispelling push-pull contention on `PC6`), and `usart6_rc_rx_task` unconditionally calls `crate::rc::poll_rc_bus_switch(now_mcu_us)` (`:1678`). `firmware/bbpilot/src/main.rs:150-151,195-232` has two `RC_MUX_WAKE` callbacks (`:202-204`, `:210-213`) plus the `1 kHz` tick (`:228`) and never reports armed/arm-staging state to `rc.rs`.
- `crates/bbcrsf/src/rc_link.rs:36-49,380-606,709-755`: `CRSF_RC_TIMEOUT_US = 150_000` duplicates `bbcore::CRSF_TIMEOUT_US` (`crates/bbcore/src/mux.rs:6`) and `GHST_TIMEOUT_US` (`crates/bbcrsf/src/ghst.rs:68`), even though `crates/bbcrsf/Cargo.toml:10` already depends on `bbcore`. `RcRxStep`, `RcPendingDrain`, and `RcPendingBridge` each embed `[RcMuxSnapshot; 16]` (`RC_MAX_QUEUED_SNAPSHOTS`) and collapse to `link_quality == 0` on overflow, requiring `invalidate_cached_channels()` (`rc_link.rs:278,709`, `ghst.rs:840`). `poll_bus_switch` (`rc_link.rs:726-755`) unlocks after `1_000_000 us` and alternates every `250_000 us` regardless of armed state.
- `crates/bbcrsf/src/rc_link.rs:201-203,207-369` & `crates/bbcrsf/src/ghst.rs:574-674,746-950`: `effective_crsf_frame_stamp` fabricates `last_frame_us`; `GhstLinkTracker` clamps `last_frame_us` to `ch5_us.min(ls_us)` (`:945`). `CrsfParser` (`parser.rs:219-330`) and `GhstParser` (`ghst.rs:574-674`) duplicate sliding-window CRC-8 framing. Both trackers scatter state across 4–6 `Option<u64>` fields + `consumer_has_healthy_snapshot`; `GhstLinkTracker` rejects `link_quality > 100` (`:891-895`) after writing `last_uplink_us` (`:889`), whereas `CrsfLinkTracker` rejects before (`rc_link.rs:292-296`), and rollback conditions differ (`rc_link.rs:300` vs `ghst.rs:856`).
- `crates/bbcore/src/mux.rs:44-64,1047-1109,1183-1197,1245-1337,1406-1435`: `CrsfInput` carries only `last_frame_us: u64`; `CommandMux` checks `is_fresh(..., CRSF_TIMEOUT_US)` across `has_fresh_rc_launch_demand`, `has_effective_launch_demand`, `request_network_arm`, `update_crsf`, and `step`. `crates/bbcore/src/reflex.rs:16-29` and `crates/bbsim/src/reflex_node.rs:51-52,180-203` feed pending RC snapshots into `CommandMux::update_crsf`.
- `git log -S`: `RC_AUTO_SCAN_DWELL_US`, `RcPendingBridge`, and `effective_crsf_frame_stamp` landed in `a34e0ba` (#8/#27); `VirtualReflexNode` adopted `RcPendingBridge` in `cf9f7d4` (#47/#96). Bench evidence (#56) confirms Ghost Átto (`PC6`, 55.5 Hz) is primary and stops UART frames on RF loss.

## Goals / Non-Goals

- **Goals:** Default factory config to fixed `GhstHalfDuplexPc6` and guarantee `USART6` never unlocks or reconfigures while armed/arm-staged; reduce pending RC snapshots in bounded insertion-ordered state derived directly from `CommandMux::update_crsf` with proven fit on every push and zero overflow disconnect; report real channel and link-stats timestamps with inclusive mux enforcement from single-source `bbcore` constants; consolidate duplicated parser framing and implicit tracker state into an explicit 3-state enum.
- **Non-Goals:** Altering `#31`/`#32` RC-loss or P4 failsafe rules, adding a param-provisioning CLI/wire command, or enabling `USART6` downlink telemetry TX (`M2.2`).

## Decisions

### Decision 1: Default `RcReceiverMode` to fixed `GhstHalfDuplexPc6` and gate `Auto` scanning via locked `RcSharedState` inhibit bit

- **Option A (Adopted, passed judge ruling):** Set `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to `RcReceiverMode::GhstHalfDuplexPc6` (`raw = 1`). Preserve stored `raw = 0` as `Auto` for legacy boards and Gate 2 swaps (fresh fixed boards need explicit `Auto` provisioning for Gate 2). Store `bus_scan_inhibited: bool` inside locked `RcSharedState` (`firmware/bbpilot/src/rc.rs`, no separate `AtomicBool`), published from `mux.is_armed() || board.is_armed() || !matches!(board.arm_latch_state(), ArmLatchState::Disarmed)` before yielding on every path (the `1 kHz` step and both `RC_MUX_WAKE` callbacks in `main.rs`). `McuRcEndpoint::poll_bus_switch(now_us, inhibited)` inhibits unlock and switching while `inhibited` (and through synchronous `rc_bus.reconfigure` on the single-core executor) and restarts dwell/unlock anchors on disarm without inventing a valid `last_valid_uplink_us`.
  - *Cost:* Small (~30 lines across `param.rs`, `rc_link.rs`, `rc.rs`, `main.rs`, `ark_h7.rs`); updates `param.rs` defaults and `bench-wiring.md` / `control-mux-and-protocols.md`.
  - *Blast radius:* Newly formatted boards never scan; legacy `BBPM` byte `40 == 0` boards stay in `Auto` while pinned across armed fades.
  - *Forecloses:* Nothing; fixed mode is default and `Auto` remains available disarmed-only.
- **Option B:** Remove `Auto` scanning completely (map legacy raw `0` to `GhstHalfDuplexPc6`, delete `poll_bus_switch` and runtime `USART6` reconfiguration).
  - *Cost:* Medium (deletes ~130 lines, updates `firmware-bsp`/`param-store` specs and Gate 2 docs).
  - *Blast radius:* Prevents zero-reflash Ghost <-> ELRS bench swaps while no provisioning CLI exists.
  - *Forecloses:* Bench Gate 2 hot-swapping until provisioning tooling lands.
- **Adopter seam:** `ParamBlock::ark_fpv_default()` selects fixed `GhstHalfDuplexPc6` (fresh boards running Gate 2 or ELRS need explicit `Auto` or `CrsfFullDuplexPc6Pc7`); `poll_bus_switch(now_us, inhibited)` receives live armed/arm-staging state before any yield.

### Decision 2: Role-derived bounded insertion-ordered reduction (`RcPendingBatch`, proven fit on every push)

- **Option A (Adopted, per judge ruling #2):** Delete `RC_MAX_QUEUED_SNAPSHOTS`, `RcPendingDrain`, `overflowed`, and `invalidate_cached_channels()`. Use one bounded insertion-ordered `RcPendingBatch` (no sequence tags, no emergency compaction pass, no overflow disconnect) embedded in `RcRxStep` and `RcPendingBridge` and returned by `RcPendingBridge::drain(&mut self)` so DMA reads and drains apply the exact same reduction while keeping arm eligibility in `CommandMux`. Store retained `RcMuxSnapshot`s in insertion order in `slots: [RcMuxSnapshot; 34]` referenced exclusively by **34 explicit role indices (`Option<u8>`)** derived 1-to-1 from `CommandMux::update_crsf` (`mux.rs:1245-1337`):
  1. `first` (`1`): entry continuity against prior drain's `last_valid_crsf` and entry first arm attempt against a prior-drain `seen_clean_disarm`.
  2. `loss_witness[3]` (`3×3 = 9`: `{ disarm?, arm?, loss }` per `VehicleDomain`) and `clear_witness[3]` (`3×2 = 6`: `{ disarm?, arm }` per domain, kept only when an `override == false` idle arm follows `loss_witness[d]` before `last_disarm`; an `override == true` idle arm unconditionally clears `loss_witness[d]`): preserves `Required` pre-launch `pending_ground_rc_loss_p4` across `idle arm -> disconnect -> fresh low` (and per-domain cycles) even after `last_disarm` runs `disarm_now()`.
  3. `last_disarm` (`1`), `post_disarm_first_arm` (`1`), `post_disarm_loss` (`1`, by monotonicity a real gap against any retained pre-gap frame needs no separate `gap_prev`), `post_loss_first_arm` (`1`): preserves final disarm (`seen_clean_disarm`), actual first arm attempt after `last_disarm` (raised-throttle rejection, idle arming, `armed_since_us`), post-disarm disconnect/gap (`Optional` arm->loss and `Required` ground P4), and post-loss recovery.
  4. Active `Arm`-tail launch/override state per domain (`3×3 = 9`): `last_non_launch[3]` (latest `!override || !launch(d)` clearing `rc_launch_since_us`, setting `launch_interrupted_at_us`, and clamping `companion_launch_since_us`), `prev_override_idle[3]` (immediate `override && !launch(d)` predecessor when `last_non_launch[d]` is `!override`, preserving `prev_override_idle` clamp), and `launch_streak_start[3]` (earliest frame of the unbroken trailing `override && launch(d)` streak anchoring `rc_launch_since_us`). On arbitrary alternating Ch 6 override bursts (`13` or `10,000` frames), each frame overwrites `last_non_launch`/`prev_override_idle`/`latest` in place (`<= 3` live slots).
  5. `continuity_bridges[4]` (`4`): greedy checkpoints promoted only when `prev_latest` is continuous with `snap` (`are_continuous` on both `last_frame_us` and `last_link_stats_us`) while `snap` would exceed either timeout from the prior retained healthy slot (cleared on disconnect/gap; since every two greedy steps advance `> T`, any `< 150 ms` stall spans `< 300 ms` channel / `< 450 ms` CRSF stats -> `<= 2 + 2 = 4` breaks, with oldest-bridge shift only on pathological `>> 150 ms` stalls).
  6. `latest` (`1`): final controls, `override_switch_active`, `arm_switch_active`, `link_quality`, and both real timestamps.
  - **Why the next input always fits:** On every `push(snap)`, roles overwritten by `snap` (always including `latest`) are updated/cleared first, leaving at most `34 - 1 = 33` role indices referencing existing slots; in-place reclamation compacts `slots[..len]` in insertion order keeping only referenced indices (`len <= 33 < 34` unconditionally), and `snap` appends at `slots[len]` (`len <= 34`).
  - *Cost:* Deletes the three 16-slot overflow queues and `invalidate_cached_channels`; `RcPendingBatch` is ~2.8 KB (`34` slots vs 64 KB Cortex-M7 stack) and simplifies `rc.rs` and `VirtualReflexNode`.
  - *Blast radius:* Exact `CommandMux` equivalence across alternating Ch 6 overrides, `idle arm -> disconnect -> fresh low`, same-batch/cross-drain raised-throttle rejection, reverse throttle order, `145 ms` stalls vs real gaps, launch interruptions, and split batches.
  - *Forecloses:* Unbounded raw frame history beyond semantically distinct `CommandMux::update_crsf` effects.
- **Option B (Rejected):** Fixed 3-event cap, forced-low flag, or ad-hoc 12-slot array + adjacent-triple compaction.
  - *Cost:* Smaller struct.
  - *Blast radius:* Fails equivalence on raised-throttle rejection, `145 ms` stall continuity, or 13 alternating Ch 6 override frames.
  - *Forecloses:* Proven bounded equivalence on arbitrary wire streams.
- **Adopter seam:** `RcPendingBridge::drain(&mut self)` returns `RcPendingBatch` whose `.snapshots()` feeds `bbcore::reflex::step_inputs` in insertion order; `overflowed` and `invalidate_cached_channels` are removed.

### Decision 3: Real timestamps and explicit inclusive mux freshness enforcement from single-source `bbcore` constants

- **Option A (Adopted, passed judge ruling):** Move `CRSF_LINK_STATS_TIMEOUT_US` (`300_000 us`) beside `CRSF_TIMEOUT_US` (`150_000 us`) in `bbcore::mux` and alias them in `bbcrsf` (`CRSF_RC_TIMEOUT_US`, `GHST_TIMEOUT_US`, `CRSF_LINK_STATS_TIMEOUT_US`). Remove `effective_crsf_frame_stamp` (`rc_link.rs:201`) and `ch5_us.min(ls_us)` (`ghst.rs:945`). Carry real `last_frame_us` and `last_link_stats_us` on `RcMuxSnapshot` and `GhstMuxSnapshot` without duplicating timeout state on `RcMuxSnapshot`; carry `last_frame_us`, `last_link_stats_us`, and `link_stats_timeout: RcLinkStatsTimeout` (`Standard150Ms` | `Crsf300Ms`) on `CrsfInput`, deriving `link_stats_timeout` from `RcMuxSnapshot.protocol` inside `to_crsf_input()`. Enforce both ages inclusively (`<=`) everywhere in `CommandMux` (`update_crsf`, `step`, `request_network_arm`, `has_fresh_rc_launch_demand`, `has_effective_launch_demand`, and cross-update continuity on both channel and link-stats stamps): the newer stamp advances `eval_now_us` only, so a stats refresh cannot renew stale sticks or erase a prior stats gap. No polling hook is needed; expiry preserves existing `Required`/`Optional` and pre-/post-launch behavior.
  - *Cost:* Updates ~35 internal `CrsfInput` test literals (`bbcore`, `bbcrsf`, `bbnav`); one production converter (`to_crsf_input`).
  - *Blast radius:* Exact microsecond expiry in `CommandMux` on both channel and link-stats ages even during UART silence, with true timestamps for diagnostics.
  - *Forecloses:* Single-timestamp `CrsfInput` coupled to a mandatory external `poll_timeout` hook.
- **Option B:** Keep `CrsfInput` single-timestamp and add `McuRcEndpoint::poll_timeout(now_us)` on every `1 kHz` tick.
  - *Cost:* Zero test literal churn; adds polling wiring in `bbpilot` and `bbsim`.
  - *Blast radius:* Splits RC freshness across two layers; forgetting `poll_timeout` silently drops link-stats expiry on silence.
  - *Forecloses:* Self-contained freshness enforcement in `CommandMux::step(now_us)`.
- **Adopter seam:** Every `CrsfInput` supplies real `last_frame_us`, `last_link_stats_us`, and `link_stats_timeout` (`RcMuxSnapshot::to_crsf_input` derives timeout from `protocol`); changing timeout constants in `bbcore::mux` propagates to `bbcrsf` at compile time.

### Decision 4: Shared internal sliding-window parser engine and explicit 3-state `LinkState<S>`

- **Option A (Adopted, passed judge ruling):** Extract `pub(crate)` `SlidingFrameWindow<const MAX_LEN: usize>` sharing length validation, DVB-S2 CRC-8 check, and single-byte sliding recovery while keeping typed sync predicates, body decode, and errors in `CrsfParser` and `GhstParser`. Replace scattered `Option<u64>` fields + `consumer_has_healthy_snapshot` in `CrsfLinkTracker` and `GhstLinkTracker` with `pub(crate)` 3-variant `LinkState<S>`: `WaitingForLinkStats { disconnect_owed }`, `LinkHealthyAwaitingChannels { stats, stats_us, disconnect_owed }`, and `Ready { stats, stats_us, channels_us }` (no second independent ready flag). Keep GHST `Ch 9-12` / `Ch 13-16` aux age tracking local to `GhstLinkTracker`. Reject invalid `link_quality > 100` before updating `last_uplink_us` or lock in both trackers, and emit one neutral disconnect snapshot on clock rollback when a disconnect is owed. Retain existing typed public parser/tracker structs.
  - *Cost:* Internal refactor of `crates/bbcrsf/src/{parser.rs,ghst.rs,rc_link.rs}`.
  - *Blast radius:* Makes invalid tracker combinations unrepresentable and eliminates CRSF/GHST rollback and `lq > 100` drift.
  - *Forecloses:* Replacing typed public trackers with one untyped enum.
- **Option B:** Merge `CrsfLinkTracker` and `GhstLinkTracker` into one public `RcLinkTracker` while leaving parsers duplicated.
  - *Cost:* Breaks direct tracker callers/tests without deduplicating framing.
  - *Blast radius:* Higher churn for less simplification.
  - *Forecloses:* Clean per-protocol tracker modules.
- **Adopter seam:** Public parser/tracker types stay drop-in except `GhstMuxSnapshot` gaining `last_link_stats_us` and `GhstLinkTracker` rejecting `link_quality > 100` before advancing `last_uplink_us`.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` §5.
- **Evidence level:** Validation is `modelled` (host equivalence/independent-oracle tests, SITL, `cargo-mutants`) and `compile-checked` (`bsp-ark-h7` and `bsp-lucid-h7` ELFs); live STM32H743 fade/stall re-checks remain `M1b` (#56) `measured` follow-up.
- **Batch equivalence proof:** Role-based `RcPendingBatch` equivalence against ordered per-frame `CommandMux::update_crsf` + one `step` remains residual risk until verified by differential tests across all listed traces (single and split batches) and mutation testing.

## Migration Plan

1. Obtain proposal approval at the updated `ateam state spec-queue` digest, clearing Task 1's hold.
2. Implement Decisions 1–4 across `bbcore`, `bbcrsf`, `firmware/bbpilot`, `bbsim`, `bbnav` tests, docs, and `openspec/specs/{crsf-mux,param-store,firmware-bsp}/spec.md` with equivalence/independent-oracle tests and `cargo-mutants`.
3. Pass `task verify`, complete cross-provider review, archive `simplify-rc-link-51`, and wait on coordinator merge release. Rollback: `git revert` the squash commit.

## Open Questions

All four design questions were resolved across hold-my-beer judge rulings `PR #145#issuecomment-7715336652` and `PR #145#issuecomment-7716057693` (`codex` `gpt-6.3-astra` `medium`): Decisions 1, 3, and 4 passed as Option A; Decision 2 replaced the rejected ad-hoc 12-slot array + emergency compaction with the exact 34-role insertion-ordered `RcPendingBatch` derived from `CommandMux::update_crsf` (with proven `<= 33 -> <= 34` fit on every push and equivalence tests covering alternating Ch 6 overrides and `Required` pre-launch `idle arm -> disconnect -> fresh low`). No open design questions remain; `Hold: OPEN-Q proposal awaits owner approval` stays open at the updated digest.
