# Design: `honest-claims-48` — Align latency, soak, boot clock, and executor claims with evidence

## Context

- `crates/bbnav/src/main.rs:322-374`: `bbnav fault-soak` (`:325`) and `bbnav soak` (`:354`) run in-process against `VirtualReflexNode` / `SimulatedLink::new(420_000, 180)` yet print `ok=true` / `passed=true` without stating simulation or absence of UART hardware. Live serial burn-in lives in `bbnav hitl-soak` (`crates/bbnav/src/soak/hitl.rs:1369-1417`, `#159`). `crates/bbsim/src/main.rs:47` and `crates/bbsim/tests/cli.rs:19` assert `bbnav fault-soak` (`#47`).
- `crates/bbnav/src/soak/fault.rs:257-268,332-371,414-575` and `crates/bbnav/src/trunk.rs:764-835`: `git log -S 'true_mcu_minus_companion_us'` confirms `#47` (`cf9f7d4`) switched the fault campaign to `CompanionTrunkCore::encode_command*`, which returns `Ok(None)` when `ClockSync` is unlocked (no true-time fallback remains). `#115` (`84f76ab`) added distinct dead-producer outages (`900..1_350`); `#116` (`c5231f5`) added causal FIFO delayed reply release.
- `firmware/bbpilot/src/main.rs:168-181`, `firmware/bbpilot/src/bsp/{mod.rs:199-244,ark_h7.rs:62-65,1958-2046,lucid_h7.rs:19-22,180-207}`: `main.rs:169` hardcodes `SYSCLK=480MHz, PLL1_Q=160MHz` and `SAFE_DISARMED`, and `lucid_h7.rs:198` hardcodes `480MHz`, instead of reading typed `pac::RCC` registers (`cr`, `cfgr.sws`, `d1cfgr`, `pllckselr`, `pllcfgr`, `plldivr(0)`, `pllfracr(0)`) and `board.is_armed()`. `tools/check_boundary.sh:6-7` forbids STM32 register symbols in `crates/bbcore/src`, `bbcrsf/src`, and `bbwire/src`.
- `firmware/bbpilot/src/{rc.rs:15-16,main.rs:193-196,bsp/ark_h7.rs:1476-1479}`, `crates/bbcrsf/src/rc_link.rs:430-432,1163-1165,2169-2285`: `git log -S 'measure_modeled_dma_override_latency_us'` confirms `#49` (`39c1ad1`) already deleted the arithmetic-only latency test. `rc.rs:15-16`, `main.rs:193-196`, and `rc_link.rs:1163-1165` still state `< 2 ms` without modelled qualification; `rc_link.rs:432` and `ark_h7.rs:1479` still cite closed-not-planned `#156` (2-wire ELRS/CRSF).
- `docs/{ROADMAP.md:20-21,BOOTSTRAP.md:19,hardware/bench-wiring.md:416,419,422,hardware/bench-verification-m1b.md:36}`, `openspec/specs/{fault-soak/spec.md:4,14,28,37-45,firmware-bsp/spec.md:19-20,26-32,47-53}`, `openspec/changes/archive/2026-11-22-fault-soak-m1-4a/proposal.md:6,10`: live specs/docs still contain `"proves"`/`"verified"` or unqualified `< 2 ms` claims; the archived 2026-11-22 proposal carries `Approved-by: Coby (2026-11-22) sha256:0e0ac68e5072`. `crates/bbnav/src/soak.rs` (12) and `soak/fault.rs` (5) hold 17 `// spec:` citations to the two existing `fault-soak` headings.
- `AGENTS.md:10` and `docs/ARCHITECTURE.md:15,29,65`: still state `Embassy + RTIC` / `Embassy/RTIC`, contradicting `#50`'s standing 2026-11-24 / 2026-12-17 owner ruling (Embassy `InterruptExecutor`; RTIC not adopted).

## Goals / Non-Goals

- **Goals:** Label `bbnav soak` / `bbnav fault-soak` actual CLI stdout with `IN-PROCESS SIMULATION / NO UART`; log a direct typed `pac::RCC` register snapshot, nominal `HSE_FREQ_HZ` separately, and `board.is_armed()` at the common boot banner; qualify remaining modelled `< 2 ms` and host-only claims in live code/docs/specs (including the three live `fault-soak` scenario titles); test an unlocked scheduled command opportunity followed by locked emission in `run_fault_campaign`; drop `RTIC` per `#50`.
- **Non-Goals:** Adding a frequency calculator, persistent `BootClockConfig`, or extra summary formatters; changing clock setup, arming/failsafe/actuator behavior, or `bbnav hitl-soak` / `bbnav trunk` output; measuring physical `< 2 ms` override latency; editing signed historical archive files.

## Decisions

### Decision 1: Single simulation label on `bbnav soak` / `bbnav fault-soak` stdout vs removing from `bbnav`
- **Option A (Recommended):** Keep both commands in `crates/bbnav` and add one explicit `IN-PROCESS SIMULATION / NO UART` label directly to each existing summary in `crates/bbnav/src/main.rs:325,354` (no extra public formatters or redundant markers). Test both commands' actual CLI stdout (`CARGO_BIN_EXE_bbnav`) for `IN-PROCESS SIMULATION / NO UART`, the passing result (`ok=true` / `passed=true`), and absence of any serial path (`/dev/`, `port=`).
  - *Cost:* ~6 lines in `main.rs` + one CLI integration test; preserves `bbsim`'s redirect (`bbsim/src/main.rs:47`) and `fault-soak` CLI names.
  - *Blast radius:* Stdout prefix of the two host-only subcommands only; `bbnav trunk`, `bbnav hitl-soak`, and `bbnav sitl` unchanged.
  - *Forecloses:* Omitting simulated soak subcommands from `bbnav` or testing only an unused formatter helper.
- **Option B:** Remove `soak` and `fault-soak` from the default `bbnav` binary (feature-gated or separate binary).
  - *Cost:* Breaks `openspec/specs/fault-soak/spec.md` CLI contract and `crates/bbsim/tests/cli.rs:19`; moving back to `bbsim` creates a `bbnav <-> bbsim` cycle.
  - *Blast radius:* High CLI/build churn across workspace and CI.
  - *Forecloses:* Running deterministic host soak commands directly from `bbnav`.
- **Adopter seam:** Operators see `IN-PROCESS SIMULATION / NO UART` on every `bbnav soak` / `bbnav fault-soak` run; `bbnav hitl-soak:` output is untouched.

### Decision 2: Direct typed `pac::RCC` register snapshot at the common boot banner vs frequency calculator / RAM cache
- **Option A (Recommended):** At the common boot banner in `firmware/bbpilot/src/main.rs:168-181` (serving both `bsp-ark-h7` and `bsp-lucid-h7`), read and log a live typed `pac::RCC` snapshot via a small read-only helper in `firmware/bbpilot/src/bsp/mod.rs` (`sws`, `hse_rdy`, `pll1_rdy`, `pll_src`, `divm1`, `divn1`, `divp1`, `divq1`, `divp1_en`, `divq1_en`, `pll1_frac_en`, `fracn1`, `d1cpre`, `hpre`), identify nominal `bsp::HSE_FREQ_HZ` separately, and log live `board.is_armed()` instead of hardcoded `SYSCLK=480MHz, PLL1_Q=160MHz ... SAFE_DISARMED`. Remove the redundant `480MHz` literal in `firmware/bbpilot/src/bsp/lucid_h7.rs:198`. Document how to check the logged RCC fields at Gate 1 (`docs/hardware/bench-wiring.md:416`), making no measured-frequency claim. No frequency calculator, no persistent `BootClockConfig` on `Board`, and zero `bbcore` boundary impact (`tools/check_boundary.sh`).
  - *Cost:* ~30 lines in `bsp/mod.rs` + ~10 lines in `main.rs`/`lucid_h7.rs`/`ark_h7.rs` (`HSE_FREQ_HZ` re-export) + Gate 1 doc update.
  - *Blast radius:* Boot-time read-only `RCC` register reads and `defmt::info!` banner only; unexpected register states print faithfully; clock init and safety/actuator paths are untouched.
  - *Forecloses:* Reporting computed `Hz` that still assume a nominal oscillator or maintaining an unused `BootClockConfig` struct.
- **Option B:** Compute `sysclk_hz` / `pll1_q_hz` in a firmware calculator or read Embassy's RAM-cached `embassy_stm32::rcc::clocks(&p.RCC)`.
  - *Cost:* Extra frequency-decoding code/structs (or a RAM cache that hides live `RCC` register mismatches) while still relying on a nominal crystal value.
  - *Blast radius:* Unnecessary firmware complexity without adding true frequency measurement.
  - *Forecloses:* Raw, assumption-free `RCC` register reporting at boot.
- **Adopter seam:** Bench Gate 1 logs raw typed `RCC` fields, nominal `hse_nom_hz`, and `armed=false` (matching updated `docs/hardware/bench-wiring.md:416`).

### Decision 3: In-place `fault-soak` edits with final simulated live scenario titles, corrected `firmware-bsp` headings, immutable archive, and unlocked->locked fallback check
- **Option A (Recommended):** Keep `openspec/changes/archive/2026-11-22-fault-soak-m1-4a/proposal.md` immutable (preserving `sha256:0e0ac68e5072`). Preserve both `fault-soak` requirement headings and their 17 `// spec:` citations (`## MODIFIED Requirements`). When merging the delta into the live `openspec/specs/fault-soak/spec.md` (Task 5), replace the three disputed scenario headings with `"Simulated CRSF override preempts companion within 1 modelled tick and the host campaign separates CRC noise from schema/direction mismatches"`, `"Simulated command-only outage checks Ping/Pong continuity and fails closed when skipped"`, and `"CLI soak checks simulated RTT, pre-blackout authority and a fresh blackout failsafe transition"` (the pending delta in `specs/fault-soak/spec.md` includes both the three final live titles and minimal superseded-on-merge stubs for the three pre-merge titles so `openspec` 1.10.0's `MODIFIED` validator passes both before and after Task 5 without changing the approved digest). Replace the two disputed `firmware-bsp` headings (`"Verified..."` and unqualified `"< 2 ms"`) via `REMOVED`+`ADDED` (updating 1 citation at `crates/bbcore/src/param.rs:3666`). Reword remaining live comments/docs (`#156` closed not planned). Add a `fault.rs` test observing a scheduled command opportunity while unlocked (asserting zero commands) followed by a command after lock under nominal traffic (conclusion limited to the exercised case).
  - *Cost:* Focused prose edits, 1 citation update, and one ~30-line unit test.
  - *Blast radius:* Comments, docs, live specs, and tests; zero citation churn across `soak.rs` / `fault.rs`.
  - *Forecloses:* Mutating a signed historical archive, churning 17 `fault-soak` citations, or leaving hardware/proof claims in live `fault-soak` scenario headings.
- **Option B:** Rename both `fault-soak` requirement headings via `REMOVED`+`ADDED` (churning 17 citations) or edit the archived 2026-11-22 proposal in place.
  - *Cost:* Unnecessary citation churn or broken historical approval digest.
  - *Blast radius:* Touches 17 test comments or alters signed archive provenance.
  - *Forecloses:* Keeping `fault-soak` headings stable and archives immutable.
- **Adopter seam:** Live `openspec/specs/fault-soak/spec.md` carries only the clean simulated scenario titles while all 17 `fault-soak` citations stay unchanged.

### Decision 4: Remove `RTIC` references per `#50` owner ruling
- **Option A (Recommended):** Update `AGENTS.md:10` and `docs/ARCHITECTURE.md:15,29,65` to distinguish today's `embassy-executor` (`executor-thread`) from the planned Embassy `InterruptExecutor` for the 4 kHz rate loop per `#50` (RTIC not adopted), preserving `AGENTS.md` size and `.agents/rules-index.md` parity (`ateam doctor --check`).
  - *Cost:* 4 lines across 2 files.
  - *Blast radius:* Documentation only.
  - *Forecloses:* Leaving the contradictory `Embassy + RTIC` claim in core docs.
- **Option B:** Drop `RTIC` without mentioning `#50`'s planned `InterruptExecutor` split.
  - *Cost:* 4 lines, but omits the recorded `#50` preemption direction.
  - *Blast radius:* Documentation only.
  - *Forecloses:* Documenting the `#50` owner ruling where contributors look first.
- **Adopter seam:** Contributors see today's thread-mode executor and `#50`'s planned `InterruptExecutor` without chasing RTIC.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, `#50`, and `docs/ARCHITECTURE.md` §5; zero vehicle control/safety behavior changes.
- **Evidence level:** All checks are `modelled` (host `cargo test`, CLI stdout checks, scoped `cargo mutants`) and `compile-checked` (`bsp-ark-h7` / `bsp-lucid-h7` ELFs); live silicon boot output and physical `< 2 ms` override latency remain unmeasured until run on bench hardware.
- **Clean-room provenance:** 100% first-principles `bbstack` / STM32 RM0433 register reads; zero GPLv3 sources.

## Migration Plan

1. Obtain proposal approval at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–5, pass `task verify` and cross-provider review, then archive `openspec/changes/honest-claims-48/` (Task 6). Rollback: `git revert` the squash commit.

## Open Questions

1. **Renewed proposal approval (Round-1 review `#issuecomment-7826057076`):** The `firmware-bsp` and `fault-soak` spec deltas were updated after Round-1 review to restore every omitted `origin/main` base obligation (`240 MHz` `HCLK`, `120 MHz` `APB1..4`, `240 MHz` timer kernels, explicit dev/release profiles, provisioned `RcSharedState` installed before spawn, board-specific nominal `16 MHz` ARK / `8 MHz` Lucid `HSE`, raw-byte COBS faults, non-finite input setpoints, and transition-age recording) while preserving all `#48` simulation labels, evidence qualifiers, three simulated live `fault-soak` scenario titles, live `pac::RCC` boot banner fields, and MCU-side `VirtualReflexNode::last_command()` unlocked->locked assertions. No gate files are touched; approving the new `ateam state spec-queue` digest clears `Hold: OPEN-Q proposal awaits owner approval`.
