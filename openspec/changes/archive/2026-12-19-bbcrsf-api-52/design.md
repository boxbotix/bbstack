# Design: Remove hard-coded channel map and ARK wiring from `bbcrsf` public API

## Context

- `crates/bbcrsf/src/lib.rs:49-50,85,128-129`: re-exports `RC_USART6_DMA_RING_BYTES`, `RcMuxSnapshot`, `RcPhysicalBus`; defines `CRSF_SWITCH_HIGH_TICKS = 1500` and `ticks_to_switch_active(ticks)` (called only inside `crates/bbcrsf`).
- `crates/bbcrsf/src/rc_link.rs:54-84,104-207,424-434,461-466,2172-2238`: `RcPhysicalBus` variants name ARK pins (`GhstHalfDuplexPc6`, `CrsfFullDuplexPc6Pc7`, `GhstHalfDuplexPc7`); `RcMuxSnapshot` duplicates raw `channels: [u16; 16]` alongside pre-projected AETR/Ch5/Ch6/`1500` fields (causing `disconnect()` to report `throttle_norm = 0.0` while rollback reports `0.5`); `RC_USART6_DMA_RING_BYTES = 32` is exported here. `git log -S` confirms `a34e0ba` (#8/#27) introduced both `RcPhysicalBus` and `RC_USART6_DMA_RING_BYTES`.
- `crates/bbcrsf/src/ghst.rs:344-347,566,633-671,700-701,795-816,866-873`: `GhstMuxSnapshot` hard-codes AETR/Ch5/Ch6/`1500` accessors; GHST `Ch 5–16` decode as `byte << 3` (highest nominal decoded value `1808`, not `1811`); `GhstLinkTracker` already tracks `last_ch9_to_12_us` / `last_ch13_to_16_us` (`Option<u64>`) and resets expired banks to `992` (`GHST_TICKS_MID`). Line `566` names `USART6` (`PC6`).
- `crates/bbcore/src/param.rs:71-112,170,185-195,302-305`: `RcReceiverMode` mirrors `RcPhysicalBus`'s pin-named variants (`raw` `0..=3`, default `1`); `BBPM` v2 enforces zero padding on `buf[128..240]`. No external caller reads derived fields on `RcMuxSnapshot` or `GhstMuxSnapshot` — only `firmware/bbpilot/src/rc.rs:179,204` and `crates/bbsim/src/reflex_node.rs:181` call `to_crsf_input()`.
- `firmware/bbpilot/src/bsp/ark_h7.rs:24,1480,1519-1617`, `firmware/bbpilot/src/rc.rs:24,52,111-123,179,204`, `crates/bbsim/src/reflex_node.rs:8-10,76,181`, `tools/boundary-baseline.txt:5-8`: `ark_h7.rs:1480` is the sole non-test consumer of `RC_USART6_DMA_RING_BYTES`; `crates/bbcrsf/src/` has `61` boundary-ratchet hits (`ghst.rs:1`, `lib.rs:1`, `rc_link.rs:59`).

## Goals / Non-Goals

- **Goals:** Parameterize stick ordering within `Ch 1–4` (`0..4`), switch placement within `Ch 5–8` (`4..8`), and switch thresholds in `bbcrsf` with validated defaults matching today's behavior while keeping `crates/bbcore/src/mux.rs` byte-identical to base; replace pin-named bus variants with wiring-topology names; move the DMA ring constant to firmware and drop `crates/bbcrsf/src/` boundary hits to `0`.
- **Non-Goals:** Mapping stick or switch roles onto `Ch 9–16` (or sticks on aux / switches on primary) before a provisioning caller needs them, changing `BBPM` Flash layout for persisted channel maps, adding future `aux_posture_stand` (`M2`/`M3` legged `P1`), or altering `CommandMux` pre-arm or `#31`/`#32` failsafe rules.

## Decisions

### Decision 1: Raw-channel snapshots with base-bank validated `RcChannelMap` parameter at `to_crsf_input`

- **Option A (Recommended — aligned with Option A of `## Round-limit read`):** Add `#![no_std]` `Copy` `RcChannelMap` (private validated fields + `RcChannelMap::new(...) -> Result<Self, RcChannelMapError>` + `const AETR_DEFAULT` / `Default`) enforcing pairwise-distinct stick roles (`roll`, `pitch`, `throttle`, `yaw`) within `Ch 1–4` (`0..4`), distinct switch roles (`arm`, `override_sw`) within `Ch 5–8` (`4..8`), and switch thresholds in the common range `(CRSF_TICKS_MID + 1)..=CRSF_TICKS_MAX` (`993..=1811`, ensuring midpoint/reset `992` is always `false`). `RcChannelMap::new` rejects any stick role outside `0..4`, any switch role outside `4..8`, any duplicate channel, or any out-of-range threshold. Thresholds compare inclusively against decoded ticks (GHST `Ch 5–8` decode as `byte << 3`, so within nominal range the highest decoded high is `1808` and will not engage at `1811`; CRSF 11-bit switches reach `1811`). Test GHST `Ch 5–8` highs of `1808` against `1808` and `1811`, and CRSF `1811` against `1811`. Project once through `RcMuxSnapshot::to_crsf_input(&map)` using `RcMuxSnapshot::from_ghst` for GHST; keep `GhstMuxSnapshot`'s base `seen_ch9_to_12` / `seen_ch13_to_16` flags (no `last_rx_us` or upper-bank timestamp fields on either snapshot) and remove fixed GHST accessors and derived stick/switch fields from `RcMuxSnapshot`. When `link_quality == 0`, `to_crsf_input` fails closed (`link_quality = 0`, switches `false`, zero sticks). Because every valid map reads sticks from `Ch 1–4` (rewritten on every GHST uplink frame) and switches from `Ch 5–8` (policed by `GhstLinkTracker`'s `LinkState::Ready` and `last_frame_us`, and by CRSF's single `0x16` frame), `to_crsf_input` needs no upper-bank branches, `bbcore::CrsfInput` keeps its base fields, and `crates/bbcore/src/mux.rs` returns byte-identical to base (`1f8ed60`). Update `ticks_to_switch_active(ticks, threshold_ticks)` (retaining `CRSF_SWITCH_HIGH_TICKS = 1500`). Firmware and SITL pass `&RcChannelMap::AETR_DEFAULT` directly at the projection sites, including synthetic disconnects, keeping the persistence deferral (`// shortcut:`) at the firmware call site (no `BBPM` Flash schema change).
  - *Cost:* Small (~85 lines in `bbcrsf`, ~6 lines across `rc.rs` and `reflex_node.rs`, net deletion of round 1–2 mux/upper-bank code, plus base-bank rejection and non-AETR / `1808`-vs-`1811` threshold tests).
  - *Blast radius:* Zero behavior change under `AETR_DEFAULT`; `crates/bbcore/src/mux.rs` is byte-identical to base (`1f8ed60`); removes the `disconnect` vs rollback `throttle_norm` discrepancy; every valid custom map reads each role from its base bank so no vehicle behaves differently from base.
  - *Forecloses:* Reading pre-projected stick/switch fields off `RcMuxSnapshot` or `GhstMuxSnapshot`, and placing roles on `Ch 9–16` (also on CRSF), sticks on aux, or switches on primary until a provisioning caller needs them through Option C of `## Round-limit read`.
- **Option B:** Store `RcChannelMap` inside `McuRcEndpoint` / trackers (keeping derived fields on `RcMuxSnapshot`) and/or add `RcChannelMap` to `ParamBlock` (`BBPM` v3) now.
  - *Cost:* Higher (tracker/endpoint constructor churn + `BBPM` migration tests with no wire setter caller today).
  - *Blast radius:* Couples protocol state machines to vehicle policy and expands `ParamBlock` without a provisioning caller.
  - *Forecloses:* Stateless re-projection of captured raw `RcMuxSnapshot` values.
- **Adopter seam:** Callers project once through `RcMuxSnapshot::to_crsf_input(&map)` (converting GHST via `RcMuxSnapshot::from_ghst`); maps placing a stick outside `0..4`, a switch outside `4..8`, duplicate channels, or unsafe thresholds fail with `Err` at `RcChannelMap::new`, thresholds must not exceed the receiver's decoded high (`1808` on GHST `Ch 5–8`, `1811` on CRSF), and doing nothing fails to compile (`to_crsf_input` arity change).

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

1. Obtain fresh proposal approval on the revised `proposal.md`, `design.md`, and `specs/crsf-mux/spec.md` at the new `ateam state spec-queue` digest, clearing Task 1's hold.
2. Implement Option A of `## Round-limit read` and Decisions 1–3: return `crates/bbcore/src/mux.rs` (and `CrsfInput` literals across `bbcore`, `bbdrv`, `bbnav`) byte-identical to base (`1f8ed60`), restrict `RcChannelMap::new` to base banks (`0..4` for sticks, `4..8` for arm/override), remove `last_rx_us` and upper-bank projection branches from `bbcrsf`, sync `openspec/specs/crsf-mux/spec.md`, and verify with independent-oracle tests (non-AETR TAER + moved `Ch 5–8` switches, base-bank/duplicate/threshold rejection, GHST `1808` vs `1811` and CRSF `1811`, and `GhstLinkTracker` gap boundaries) plus `cargo-mutants`.
3. Pass `task verify`, complete cross-provider review, archive `bbcrsf-api-52`, and wait on coordinator merge release. Rollback: `git revert` the squash commit.

## Open Questions

1. **Decision 1 (needs ruling):** Approve Option A (single projection via `RcMuxSnapshot::to_crsf_input(&map)` using `RcMuxSnapshot::from_ghst` for GHST, validated base-bank `RcChannelMap` with sticks in `0..4`, distinct arm/override switches in `4..8`, inclusive thresholds in `993..=1811`, `crates/bbcore/src/mux.rs` returned byte-identical to base, firmware/SITL passing `&RcChannelMap::AETR_DEFAULT` directly at projection sites, no `BBPM` Flash schema change in `#52`)? **Recommended: Option A.**
2. **Decision 2 (needs ruling):** Approve Option A (rename `bbcore::param::RcReceiverMode` variants in lockstep with `bbcrsf::RcPhysicalBus`, keeping raw bytes `0..=3` unchanged) vs Option B (rename `bbcrsf::RcPhysicalBus` only)? **Recommended: Option A.**
3. **Decision 3 (needs ruling):** Approve Option A (move `USART6_DMA_RX_RING_BYTES = 32` to `ark_h7.rs` and drop `crates/bbcrsf/src/` boundary baseline to `0`)? **Recommended: Option A.**
4. **Role placement (needs ruling, raised by the round-limit read below):** which channels may carry a stick or switch role? **Recommended: Option A of the read.**

## Round-limit read

Outside design read after three `Verdict: REQUEST CHANGES` records (`PR #188#issuecomment-7872191468`, `-7872488197`, `-7872810804`) and judge ruling `-7872885642`, at head `81c7a37` against base `1f8ed60`. Architect: `claude` (`claude-fable-5-2`, `high`), as the herdr host reported; implementer: `gemini` (`gemini-4-neon`, `high`); reviewer: `codex` (`gpt-6.3-astra`, `high`). This is not a review and rules nothing. All of it is by reading (`modelled`); I ran no test and no reproduction.

### 1. Do the open findings share a mechanism? Yes

- **Base:** the GHST tracker decides readiness by packet order. `Ready` needs healthy stats and then a post-health `Ch 5–8` frame (`crates/bbcrsf/src/lib.rs:275-292`, `crates/bbcrsf/src/ghst.rs:800-804`); when either goes stale it clears readiness and every aux value (`lib.rs:349-373`, `ghst.rs:772-777`) and emits nothing until both return in order (`ghst.rs:838-854`). Sticks are `Ch 1–4`, rewritten by every uplink packet (`ghst.rs:799,811,831`), and both switches sit in that one bank (`1f8ed60:crates/bbcrsf/src/ghst.rs:649,665`). So every sample the base mux sees is live in the packet or comes from the bank the tracker already polices, and the mux needs only stamp deltas (`1f8ed60:crates/bbcore/src/mux.rs:1391-1400,1423`).
- **This change:** a role may sit in `Ch 9–12` or `Ch 13–16`, banks the tracker ages on their own without touching readiness (`ghst.rs:656-657,779-792`). They are enforced by a stateless projection that folds them into one minimum timestamp (`crates/bbcrsf/src/rc_link.rs:316-334`). One projected input then mixes samples of different ages, and the mux must recover from timestamps what the tracker knew from packet order.
- **The rounds are that one gap, three times.** Round 1: the minimum hid the packet's own receive time, so `rx_us` was added (`crates/bbcore/src/mux.rs:77,117-118,943`). Round 2: a returning bank re-presented a cached arm-low, so `pre_arm_sample_us` and `clean_disarm_min_sample_us` were added (`rc_link.rs:336-351`, `mux.rs:972,1405-1409,1437-1442,1450-1454`). Round 3, open: frames completed in one read share one stamp (`rc_link.rs:848-866`), so the `>=` at `mux.rs:1453` cannot order them. Each asks whether a role's sample is live or cached, a question that exists only for a role outside the bank the tracker polices.

### 2. Is that mechanism needed? Not on the evidence

- **No caller.** Only `AETR_DEFAULT` reaches a mux (`firmware/bbpilot/src/rc.rs:175,202`, `crates/bbsim/src/reflex_node.rs:182`), and `rc.rs:201` defers map loading until provisioning exists. `git log -S RcChannelMap` lists only this branch's three commits. At base nothing outside tests read the upper-bank flags (`1f8ed60:crates/bbcrsf/src/ghst.rs:643-644`, written at `757-758,846-847,871-872`).
- **No requirement.** #52 asks for a configurable order and thresholds with today's defaults, one non-AETR test and no ARK names. The test that meets it keeps sticks on `Ch 1–4` and puts the switches on `Ch 7` and `Ch 8` (`rc_link.rs:2757-2759`). `aux_posture_stand` (`docs/ROADMAP.md:16`, `docs/ARCHITECTURE.md:30`) is a non-goal here (line 14 above), and a third switch still fits `Ch 5–8`. The only source is Decision 1A (line 20 above) and the fourth clause of the delta scenario (`specs/crsf-mux/spec.md:10`).
- **What it costs today.** About 60 changed non-test lines on the arming path in `mux.rs`, run for every vehicle. They include default-map differences the approved design did not state (line 22 above says zero): the continuity test is rewritten (`mux.rs:1415-1421`) and one base test's history was changed to fit it (`mux.rs:7468-7477`), and `set_domain`, `set_rc_policy` and `note_touchdown` now drop RC continuity (`mux.rs:1086,1099,1136`). Add about 850 lines of upper-bank history tests (`rc_link.rs:3146-3995`) and two new `CrsfInput` fields threaded through seven other files.

### 3. Simplest design that is never worse than base

One decision: which channels may carry a role.

- **Option A (Recommended): each role stays in the bank it has at base.** The four stick roles take any order within `Ch 1–4`; arm and override take any two distinct channels of `Ch 5–8`; thresholds stay as approved; `RcChannelMap::new` rejects anything else. Remove the upper-bank branches and `pre_arm_sample_us` from the projection (`rc_link.rs:316-351`), `last_rx_us` from both snapshots, `rx_us` and `pre_arm_sample_us` from `CrsfInput`, and `clean_disarm_min_sample_us` with the three added `last_valid_crsf = None` lines. `crates/bbcore/src/mux.rs` returns byte-identical to base.
  - *Why never worse:* for every valid map each role is read from the same bank, written at the same site with the same stamp, as its base role (`ghst.rs:799-804`; CRSF carries all sixteen in one frame, `rc_link.rs:422-433`). The mux receives the base's input sequence with values permuted and thresholded, and the mux is the base's. Each round's history needs two mapped banks, or a switch off `Ch 5–8`, and cannot be built.
  - *Vehicle:* none behaves differently from base. A map placing a role elsewhere is refused when it is built; nothing fails at run time.
  - *Cost:* net deletion plus rejection tests. *Blast radius:* arming path identical to base; the map, thresholds, wiring names and ring move all stay. *Forecloses:* roles on `Ch 9–16` (also on CRSF, where one frame would make them safe), sticks on aux, switches on primary, until a provisioning caller needs them through Option C.
- **Option B: any role within `Ch 1–8`** (the ruling's candidate wording). By reading, this alone does not return the mux to base. A switch on `Ch 1–4` changes in packets that advance neither the frame nor the stats stamp (`ghst.rs:805-806,830-832`), so base evaluation time (`1f8ed60:crates/bbcore/src/mux.rs:99,1374`) lags the arm edge, which is the round-1 expired-command class. That edge is also judged against a `Ch 5–8` stick cached from an earlier frame. *Cost:* keep `rx_us` and add a stick-age rule. *Blast radius:* mux differs from base. *Forecloses:* less than A, for maps nobody has asked for.
- **Option C: keep `Ch 9–16` roles and decide eligibility once, in the tracker.** The tracker is told which banks a map requires; `Ready` needs stats and then every required bank, and a stale required bank clears readiness as `Ch 5–8` does now (`lib.rs:349-373`). The mux keeps `rx_us` only. *Cost:* tracker and endpoint constructors take vehicle policy, which Decision 1 Option B was rejected for (lines 24-27 above), and new readiness state lands on the safety path with no caller. *Blast radius:* default readiness is unchanged only if an empty required set is shown equal to today. *Forecloses:* re-projecting one captured snapshot through different maps.
- **Option D: a fourth fix in the mux,** tracking which roles each packet updated, as round 3 suggests. *Cost:* more provenance state in `CommandMux`. *Blast radius:* every vehicle's arming path again. *Forecloses:* arguing never-worse by construction; three rounds of mux-side timestamps have not closed it.
- **Adopter seam:** under A a rejected map is an `Err` at construction and doing nothing keeps `AETR_DEFAULT`; under C every tracker and endpoint constructor call changes.

**Needs an owner ruling:** does any vehicle, radio setup or milestone need a stick or switch outside its base bank before a provisioning path exists? If not, Option A. The choice replaces the fail-closed clause of Decision 1A (lines 20 and 22 above), the delta's fourth clause (`specs/crsf-mux/spec.md:10`) and tasks 2(d), 6 and 7. The developer run revises those and `proposal.md`, and the new digest needs a fresh approval before code resumes.

Not checked: no host run of Option A's equivalence or of Option B's lag; 2-wire CRSF stays host-only (`docs/ARCHITECTURE.md:108`). Residual risk: until the revision lands, the branch still arms on the round-3 history for custom GHST maps that no firmware or SITL caller can construct.
