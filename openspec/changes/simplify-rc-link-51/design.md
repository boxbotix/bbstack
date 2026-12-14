# Design: Simplify RC link layer

## Context

- `crates/bbcore/src/param.rs:73-114,187-199`: `RcReceiverMode` defaults to `Auto` (`0`); `GhstHalfDuplexPc6` (`1`), `CrsfFullDuplexPc6Pc7` (`2`), `GhstHalfDuplexPc7` (`3`). `ParamBlock::ark_fpv_default()` sets `rc_receiver_mode: RcReceiverMode::Auto`. `save_params_if_changed` (`ark_h7.rs:1794`, `lucid_h7.rs:109`) has zero CLI/wire callers today.
- `firmware/bbpilot/src/bsp/ark_h7.rs:1556-1687`: `ArkUsart6RcBus::reconfigure` sets `cfg.tx_config = OutputConfig::OpenDrainPullUp` in all 3 bus modes (including `CrsfFullDuplexPc6Pc7` at `:1590`, dispelling push-pull contention on `PC6`), and `usart6_rc_rx_task` unconditionally calls `crate::rc::poll_rc_bus_switch(now_mcu_us)` (`:1678`) with no armed check. `firmware/bbpilot/src/main.rs:150-151,195-232` never reports armed/arm-staging state to `rc.rs`.
- `crates/bbcrsf/src/rc_link.rs:36-49,380-606,709-755`: `CRSF_RC_TIMEOUT_US = 150_000` duplicates `bbcore::CRSF_TIMEOUT_US` (`crates/bbcore/src/mux.rs:6`) and `GHST_TIMEOUT_US` (`crates/bbcrsf/src/ghst.rs:68`), even though `crates/bbcrsf/Cargo.toml:10` already depends on `bbcore`. `RcRxStep`, `RcPendingDrain`, and `RcPendingBridge` each embed `[RcMuxSnapshot; 16]` (`RC_MAX_QUEUED_SNAPSHOTS`) and collapse to `link_quality == 0` on overflow, requiring `invalidate_cached_channels()` (`rc_link.rs:278,709`, `ghst.rs:840`). `poll_bus_switch` (`rc_link.rs:726-755`) unlocks after `1_000_000 us` and alternates every `250_000 us` regardless of armed state.
- `crates/bbcrsf/src/rc_link.rs:201-203,207-369` & `crates/bbcrsf/src/ghst.rs:574-674,746-950`: `effective_crsf_frame_stamp` fabricates `last_frame_us`; `GhstLinkTracker` clamps `last_frame_us` to `ch5_us.min(ls_us)` (`:945`). `CrsfParser` (`parser.rs:219-330`) and `GhstParser` (`ghst.rs:574-674`) duplicate sliding-window CRC-8 framing. Both trackers scatter state across 4–6 `Option<u64>` fields + `consumer_has_healthy_snapshot`; `GhstLinkTracker` rejects `link_quality > 100` (`:891-895`) *after* writing `last_uplink_us` (`:889`), whereas `CrsfLinkTracker` rejects before (`rc_link.rs:292-296`), and rollback conditions differ (`rc_link.rs:300` vs `ghst.rs:856`).
- `crates/bbcore/src/mux.rs:44-64,1047-1052,1183-1197,1245-1337,1406-1435`: `CrsfInput` carries only `last_frame_us: u64`; `CommandMux` checks `is_fresh(..., CRSF_TIMEOUT_US)` and follows `#31`/`#32` RC-loss policy. `crates/bbcore/src/reflex.rs:16-29` and `crates/bbsim/src/reflex_node.rs:51-52,180-203` feed pending RC snapshots into `CommandMux::update_crsf`.
- `git log -S`: `RC_AUTO_SCAN_DWELL_US`, `RcPendingBridge`, and `effective_crsf_frame_stamp` landed in `a34e0ba` (#8/#27); `VirtualReflexNode` adopted `RcPendingBridge` in `cf9f7d4` (#47/#96). Hardware bench evidence (#56) confirms Ghost Átto (`PC6`, 55.5 Hz) is the primary receiver and stops UART frames on RF loss.

## Goals / Non-Goals

- **Goals:** Default factory config to a fixed receiver mode and guarantee `USART6` is never reconfigured while armed; eliminate overflow-induced failsafes on consumer stalls shorter than `150 ms` while preserving disconnect and disarm edges; report real channel and link-stats receive timestamps and enforce link-stats timeout explicitly from single-source `bbcore` constants; consolidate duplicated parser framing and implicit tracker state into an explicit state enum.
- **Non-Goals:** Altering `#31`/`#32` RC-loss or P4 failsafe rules, adding a param-provisioning CLI/wire command, or enabling `USART6` downlink telemetry TX (`M2.2`).

## Decisions

### Decision 1: Default `RcReceiverMode` to fixed `GhstHalfDuplexPc6` and gate `Auto` scanning strictly to disarmed

- **Option A (Recommended):** Set `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to `RcReceiverMode::GhstHalfDuplexPc6` (`raw = 1`, matching primary Ghost Átto hardware in `docs/hardware/bench-wiring.md:6` and #56). Keep `RcReceiverMode::Auto` (`raw = 0`) for `BBPM` v1/v2 backward compatibility and bench pigtail swaps (`docs/hardware/bench-wiring.md:416`), and add an `armed: bool` parameter to `McuRcEndpoint::poll_bus_switch(now_us, armed)` fed by an `AtomicBool` in `firmware/bbpilot/src/rc.rs` (`mux.is_armed() || board.is_armed() || !matches!(board.arm_latch_state(), ArmLatchState::Disarmed)`). While `armed == true`, `poll_bus_switch` returns `None` without unlocking or advancing scan timers; on disarm, silence/dwell anchors reset so re-scanning never fires immediately.
  - *Cost:* Small (~25 lines across `param.rs`, `rc_link.rs`, `rc.rs`, `main.rs`, `ark_h7.rs`); updates `param.rs` default assertions and `bench-wiring.md` / `control-mux-and-protocols.md`.
  - *Blast radius:* Newly formatted boards never scan; existing bench boards with `BBPM` byte `40 == 0` continue working in `Auto` while staying locked across armed fades.
  - *Forecloses:* Nothing; fixed mode is the default and `Auto` remains available disarmed-only.
- **Option B:** Remove `Auto` bus-scanning entirely (decode legacy raw `0` as fixed `GhstHalfDuplexPc6`, delete `poll_bus_switch`, `poll_rc_bus_switch`, `USART6_IDLE_POLL_US`, and runtime `ArkUsart6RcBus::reconfigure`).
  - *Cost:* Medium (deletes ~130 lines including post-init `unsafe` peripheral re-cloning; updates `firmware-bsp` and `param-store` specs and Gate 2 bench docs).
  - *Blast radius:* Prevents zero-reflash Ghost <-> ELRS pigtail swaps on the bench because no runtime param-write CLI exists yet.
  - *Forecloses:* Bench Gate 2 hot-swapping until provisioning tooling exists.
- **Adopter seam:** `ParamBlock::ark_fpv_default()` now selects fixed `GhstHalfDuplexPc6` (ELRS benches must set `CrsfFullDuplexPc6Pc7` or `Auto`); callers of `McuRcEndpoint::poll_bus_switch(now_us, armed)` must pass live armed state (`true` inhibits all bus switches).

### Decision 2: Replace the three 16-slot overflow queues with one O(1) coalescing batch (`<= 3` snapshots, zero overflow)

- **Option A (Recommended):** Delete `RC_MAX_QUEUED_SNAPSHOTS`, `RcPendingDrain`, `overflowed`, and `invalidate_cached_channels()` across `McuRcEndpoint`, `CrsfLinkTracker`, and `GhstLinkTracker`. Introduce one compact O(1) `RcPendingBatch` (used inside `RcRxStep`, inside `RcPendingBridge`, and returned by `RcPendingBridge::drain(&mut self)`) tracking at most 3 ordered events with arrival sequence tags: the newest `link_quality == 0` disconnect, the newest healthy `arm_switch_active == false` disarm snapshot, and the latest snapshot (deduplicated on drain in exact arrival order).
  - *Cost:* Net deletion of ~160 lines in `rc_link.rs` and simplification of `firmware/bbpilot/src/rc.rs` and `bbsim::VirtualReflexNode` (`drain()` no longer needs `&mut McuRcEndpoint`).
  - *Blast radius:* Arbitrary consumer stalls `< 150 ms` coalesce cleanly with zero failsafe; `[lq=0, healthy]`, `[healthy, lq=0]`, `[disarm, lq=0]`, and `[disarm_idle, arm_idle]` all match per-frame `CommandMux` semantics.
  - *Forecloses:* Preserving an intermediate `arm=true` raised-throttle snapshot followed by an `arm=true` idle-throttle snapshot within the exact same drain window (see Risks).
- **Option B:** Latest snapshot plus boolean `saw_disconnect` and `saw_disarm_edge` flags where `saw_disarm_edge` overrides `latest.arm_switch_active = false` for that tick.
  - *Cost:* Slightly smaller struct (~10 lines fewer than Option A).
  - *Blast radius:* Delays a legitimate `[arm=false, arm=true]` arm cycle landing in one drain by an extra RC frame, and cannot represent `[disarm, lq=0]` vs `[lq=0, disarm]` ordering distinctly.
  - *Forecloses:* Single-drain `[disarm_idle, arm_idle]` parity with `CommandMux`.
- **Adopter seam:** `RcPendingBridge::drain(&mut self)` returns `RcPendingBatch` whose `.snapshots()` yields `0..=3` `RcMuxSnapshot`s in arrival order for `bbcore::reflex::step_inputs`; `overflowed` and `invalidate_cached_channels` are removed.

### Decision 3: Report real frame and link-stats timestamps on `RcMuxSnapshot` / `CrsfInput` and enforce link-stats timeout in `CommandMux`

- **Option A (Recommended):** Move `CRSF_LINK_STATS_TIMEOUT_US` (`300_000 us`) beside `CRSF_TIMEOUT_US` (`150_000 us`) in `bbcore::mux` and re-export/alias them in `bbcrsf` (`CRSF_RC_TIMEOUT_US`, `GHST_TIMEOUT_US`, `CRSF_LINK_STATS_TIMEOUT_US` — zero duplicated literals). Delete `effective_crsf_frame_stamp` (`rc_link.rs:201`) and `ch5_us.min(ls_us)` clamping (`ghst.rs:945`). Carry real `last_frame_us` (channel frame rx time) and `last_link_stats_us` (link-stats rx time) on `RcMuxSnapshot`, `GhstMuxSnapshot`, and `CrsfInput`, plus `pub link_stats_timeout: RcLinkStatsTimeout` (`Standard150Ms` for GHST / `Crsf300Ms` for CRSF) on `CrsfInput`. Enforce both freshness windows explicitly via `CrsfInput::is_fresh_at(now_us)` in `CommandMux::{update_crsf, step, request_network_arm, has_fresh_rc_launch_demand}`, using `rc.latest_timestamp_us()` (`last_frame_us.max(last_link_stats_us)`) for `eval_now_us`.
  - *Cost:* Updates `CrsfInput` literals in ~35 internal tests (`bbcore`, `bbcrsf`, `bbnav`); zero production callers outside `RcMuxSnapshot::to_crsf_input`.
  - *Blast radius:* Single authoritative freshness check in `CommandMux` at the exact microsecond boundary (`300_001 us` CRSF / `150_001 us` GHST), even under total UART silence, with real timestamps for logging and diagnostics.
  - *Forecloses:* Keeping `CrsfInput` single-timestamp without a mandatory host polling hook.
- **Option B:** Keep `CrsfInput` single-timestamp (`last_frame_us` = real channel time) and add a mandatory `McuRcEndpoint::poll_timeout(now_us)` tick hook in `bbpilot` and `bbsim` emitting a `lq == 0` disconnect on link-stats expiry.
  - *Cost:* Zero edits to `CrsfInput` test literals; adds tick-polling wiring in `bbpilot` and `bbsim`.
  - *Blast radius:* Splits RC freshness enforcement across two layers; any caller omitting `poll_timeout(now_us)` silently loses link-stats expiry on UART silence.
  - *Forecloses:* Self-contained freshness enforcement inside `CommandMux::step(now_us)`.
- **Adopter seam:** Every `CrsfInput` provides real `last_frame_us`, `last_link_stats_us`, and `link_stats_timeout` (`RcMuxSnapshot::to_crsf_input` sets them automatically); changing `CRSF_TIMEOUT_US` or `CRSF_LINK_STATS_TIMEOUT_US` in `bbcore::mux` updates `bbcrsf` at compile time.

### Decision 4: Share one internal sliding-window parser engine and one explicit `LinkState<S>` enum across CRSF and GHST

- **Option A (Recommended):** Extract a `pub(crate)` `SlidingFrameWindow<const MAX_LEN: usize>` shared by `CrsfParser` and `GhstParser` and a `pub(crate)` 3-variant `LinkState<S>` (`WaitingForLinkStats`, `LinkHealthyAwaitingChannels`, `Ready`) shared by `CrsfLinkTracker` and `GhstLinkTracker`. Keep the public `CrsfParser`, `GhstParser`, `CrsfLinkTracker`, and `GhstLinkTracker` types intact; unify clock-rollback handling (`Ready` or `consumer_needs_disconnect` emits one disconnect with neutral channels) and move `GhstLinkTracker`'s `link_quality > 100` check before `last_uplink_us` updates to match `CrsfLinkTracker`.
  - *Cost:* Moderate refactor internal to `crates/bbcrsf/src/{parser.rs,ghst.rs,rc_link.rs}`; preserves protocol-typed public APIs and golden-vector tests.
  - *Blast radius:* Makes invalid tracker states (`Ready` without healthy stats, `is_ready()` disagreeing with consumer state) unrepresentable and eliminates CRSF/GHST rollback and `lq > 100` drift.
  - *Forecloses:* Collapsing both protocol trackers into a single untyped public struct.
- **Option B:** Replace `CrsfLinkTracker` and `GhstLinkTracker` with one public `RcLinkTracker` enum while leaving `CrsfParser` and `GhstParser` duplicated.
  - *Cost:* Breaks direct `CrsfLinkTracker` / `GhstLinkTracker` APIs and tests while leaving sliding-window parser duplication intact.
  - *Blast radius:* Higher test churn with less structural deduplication.
  - *Forecloses:* Clean per-protocol tracker modules.
- **Adopter seam:** Public parser/tracker types stay drop-in except `GhstMuxSnapshot` gaining `last_link_stats_us` and `GhstLinkTracker` now rejecting `link_quality > 100` before advancing `last_uplink_us`.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31` (RC loss routes to P4 under `Required` and keeps healthy companion under `Optional`; fresh `arm == false` always hard-disarms), `#32` (domain P4 actions), `#41`, and `docs/ARCHITECTURE.md` §5.
- **Evidence level:** All checks will be `modelled` (host unit/SITL/independent-oracle tests and `cargo-mutants`) and `compile-checked` (`bsp-ark-h7` and `bsp-lucid-h7` ELFs); live STM32H743 RF-fade and consumer-stall bench re-checks remain `M1b` (#56) `measured` follow-up.
- **Same-drain raised-throttle coalesce:** Under Decision 2 Option A, two consecutive `arm=true` frames arriving in the *same* drain window where the first had raised throttle and the second had idle throttle coalesce to the latest `arm=true` frame (at 1 kHz draining 55–500 Hz RC, physical stick travel spans tens of ticks).

## Migration Plan

1. Obtain proposal/design approval (`Hold: OPEN-Q proposal awaits owner approval`) at the `ateam state spec-queue` digest.
2. Implement Decisions 1–4 across `bbcore`, `bbcrsf`, `firmware/bbpilot`, `bbsim`, `bbnav` tests, docs, and `openspec/specs/{crsf-mux,param-store,firmware-bsp}/spec.md` with independent-oracle tests and `cargo-mutants` checks.
3. Pass `task verify`, complete cross-provider review, archive `simplify-rc-link-51`, and wait on coordinator merge release. Rollback: `git revert` the squash commit.

## Open Questions

1. **[Owner/Judge ruling needed — Decision 1]** Confirm **Option A (Recommended)**: default `ParamBlock::ark_fpv_default()` to fixed `RcReceiverMode::GhstHalfDuplexPc6` (`1`) while keeping `Auto` (`0`) strictly disarmed-only for `BBPM` v1/v2 compatibility and bench pigtail swaps — or choose **Option B** (remove `Auto` scanning completely) or fixed `CrsfFullDuplexPc6Pc7` (`2`) as the default?
2. **[Owner/Judge ruling needed — Decision 2]** Confirm **Option A (Recommended)**: O(1) 3-event arrival-ordered coalescing (`disconnect`, `disarm`, `latest`, zero overflow, accepting that same-drain `[arm_raised, arm_idle]` coalesces to `latest`) — or choose **Option B** (force `arm_switch_active = false` whenever a disarm edge occurred in the drain)?
3. **[Owner/Judge ruling needed — Decision 3]** Confirm **Option A (Recommended)**: carry real `last_frame_us`, `last_link_stats_us`, and typed `RcLinkStatsTimeout` on `CrsfInput` and enforce both in `CommandMux` from `bbcore` constants — or choose **Option B** (`McuRcEndpoint::poll_timeout(now_us)` tick hook)?
4. **[Owner/Judge ruling needed — Decision 4]** Confirm **Option A (Recommended)**: internal shared `SlidingFrameWindow` + explicit 3-variant `LinkState<S>` behind existing typed public parser/tracker structs — or choose **Option B**?
