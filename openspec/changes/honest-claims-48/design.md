# Design: `honest-claims-48` — Align latency, soak, boot clock, and executor claims with evidence

## Context

- `crates/bbnav/src/main.rs:322-374`: `bbnav fault-soak` (`:325`) and `bbnav soak` (`:354`) run in-process against `VirtualReflexNode` / `SimulatedLink::new(420_000, 180)` yet print `ok=true` / `passed=true` without indicating simulation or absence of UART hardware. Live serial burn-in now lives in `bbnav hitl-soak` (`crates/bbnav/src/soak/hitl.rs:1369-1417`, `#159`). `crates/bbsim/src/main.rs:47` and `crates/bbsim/tests/cli.rs:19` assert the `bbnav fault-soak` command name (`#47`).
- `crates/bbnav/src/soak/fault.rs:257-268,332-371,414-575` and `crates/bbnav/src/trunk.rs:764-835`: `git log -S 'true_mcu_minus_companion_us'` confirms `#47` (`cf9f7d4`) replaced the old `bbsim` hand-encoded companion with `CompanionTrunkCore::encode_command*`, which returns `Ok(None)` when `ClockSync` is unlocked (no true-time fallback remains). `#115` (`84f76ab`) added distinct dead-producer command-only outages (`900..1_350`) separate from `kill -9` + loopback (`1_500..2_200`) and mid-frame wire pull (`2_600..3_050`); `#116` (`c5231f5`) added causal FIFO delayed reply release.
- `firmware/bbpilot/src/main.rs:168-181`, `firmware/bbpilot/src/bsp/{mod.rs:199-244,ark_h7.rs:62-65,1958-2046,lucid_h7.rs:19-22,180-207}`: `main.rs:169` hardcodes `SYSCLK=480MHz, PLL1_Q=160MHz` and `SAFE_DISARMED`, and `lucid_h7.rs:198` hardcodes `480MHz`, instead of reading `pac::RCC` (`cr`, `cfgr.sws`, `d1cfgr.d1cpre`, `pllckselr`, `pllcfgr`, `plldivr`, `pllfracr`) and `board.is_armed()`. `tools/check_boundary.sh:6-7` forbids STM32 register symbols in `crates/bbcore/src`, `bbcrsf/src`, and `bbwire/src`.
- `firmware/bbpilot/src/{rc.rs:15-16,main.rs:193-196,bsp/ark_h7.rs:1476-1479}`, `crates/bbcrsf/src/rc_link.rs:430-432,1163-1165,2169-2285`: `git log -S 'measure_modeled_dma_override_latency_us'` confirms `#49` (`39c1ad1`) already deleted the arithmetic-only latency test. `rc.rs:15-16`, `main.rs:193-196`, and `rc_link.rs:1163-1165` still state `< 2 ms` without qualifying it as modelled; `rc_link.rs:432` and `ark_h7.rs:1479` still cite closed-not-planned `#156` (2-wire ELRS/CRSF).
- `docs/{ROADMAP.md:20-21,BOOTSTRAP.md:19,hardware/bench-wiring.md:416,419,422,hardware/bench-verification-m1b.md:36}`, `openspec/specs/{fault-soak/spec.md:4,14,37-45,firmware-bsp/spec.md:19-20,26-32,47-53}`, `openspec/changes/archive/2026-11-22-fault-soak-m1-4a/proposal.md:6,10`: live specs/docs still contain `"proves"`/`"verified"` for host-only checks or unqualified `< 2 ms` claims; the archived 2026-11-22 proposal carries `Approved-by: Coby (2026-11-22) sha256:0e0ac68e5072`.
- `AGENTS.md:10` and `docs/ARCHITECTURE.md:15,29,65`: still state `Embassy + RTIC` / `Embassy/RTIC`, contradicting `#50`'s standing 2026-11-24 / 2026-12-17 owner ruling (Embassy `InterruptExecutor`; RTIC not adopted).

## Goals / Non-Goals

- **Goals:** Unambiguously tag `bbnav soak` / `bbnav fault-soak` output as in-process simulation; report live `pac::RCC` register clock configuration and `board.is_armed()` in firmware boot logs; qualify all remaining modelled `< 2 ms` and host-only claims in live code/docs/specs; add a host regression test proving `run_fault_campaign` emits zero commands before `ClockSync` lock; remove `RTIC` per `#50`.
- **Non-Goals:** Changing clock setup, arming/failsafe/actuator behavior, or `bbnav hitl-soak` / `bbnav trunk` output; measuring physical `< 2 ms` override latency on hardware; altering signed historical archive files.

## Decisions

### Decision 1: Simulation-labeled `bbnav soak` / `bbnav fault-soak` output vs moving out of `bbnav`
- **Option A (Recommended):** Keep `bbnav soak` and `bbnav fault-soak` in `crates/bbnav`, extract pure formatters (`format_soak_summary` in `soak.rs`, `format_fault_campaign_summary` in `soak/fault.rs`), and emit `bbnav soak [SIMULATION / NO UART]: evidence=modelled transport=simulated_in_process ...` and `bbnav fault-soak [SIMULATION / NO UART]: evidence=modelled transport=simulated_in_process ...` alongside unit tests verifying both lines cannot be confused with `bbnav hitl-soak` (`port=/dev/ttyAMA*`).
  - *Cost:* ~45 lines across `soak.rs`, `soak/fault.rs`, `main.rs` + unit tests; preserves `bbsim`'s redirect (`bbsim/src/main.rs:47`) and `fault-soak` spec CLI names.
  - *Blast radius:* Stdout prefix/fields of the two host-only subcommands only; `bbnav trunk`, `bbnav hitl-soak`, and `bbnav sitl` unchanged.
  - *Forecloses:* Omitting simulated soak subcommands from the `bbnav` binary entirely.
- **Option B:** Remove `soak` and `fault-soak` from the default `bbnav` binary (behind a non-default feature or separate crate).
  - *Cost:* Breaks `openspec/specs/fault-soak/spec.md` CLI contract and `crates/bbsim/tests/cli.rs:19`; moving back to `bbsim` creates a `bbnav <-> bbsim` cycle.
  - *Blast radius:* High CLI/build churn across workspace and CI scripts.
  - *Forecloses:* Running deterministic host soak commands directly from `bbnav`.
- **Adopter seam:** Operators see `[SIMULATION / NO UART]: evidence=modelled transport=simulated_in_process` on every `bbnav soak` / `bbnav fault-soak` line; scripts checking `bbnav hitl-soak:` are unaffected.

### Decision 2: Live `STM32H743` `pac::RCC` register readback vs `embassy_stm32::rcc::clocks`
- **Option A (Recommended):** Read live `pac::RCC` registers (`cr`, `cfgr.sws`, `d1cfgr.d1cpre`, `pllckselr`, `pllcfgr`, `plldivr`, `pllfracr`) via typed PAC accessors in `firmware/bbpilot/src/bsp/mod.rs` (`read_boot_clocks(hse_freq_hz)`), decode frequencies in a pure `const fn compute_boot_clocks` verified at compile time with independent RM0433 `const` assertions (ARK `16 MHz` HSE -> `480/160 MHz`, Lucid `8 MHz` HSE -> `480/160 MHz`, `HSI`/`CSI`/`HSE` fallbacks, `D1CPRE`, disabled `PLL1`/`DIVQ1EN`, fractional `FRACN1`), store `BootClockConfig` on `Board` for both BSPs, and log register-derived `sws`, `sysclk_hz`, `pll1_q_hz`, and live `armed={}` (`board.is_armed()`) in `main.rs` and `lucid_h7.rs` (updating `docs/hardware/bench-wiring.md:416`). Document that frequencies derive from live `RCC` latches plus nominal crystal `HSE_FREQ_HZ` (no internal external-frequency counter).
  - *Cost:* ~85 lines in `firmware/bbpilot/src/bsp/mod.rs` (including `const` assertions), ~20 lines across `ark_h7.rs`, `lucid_h7.rs`, `main.rs`; zero `bbcore` boundary impact (`tools/check_boundary.sh`).
  - *Blast radius:* Boot-time read-only `RCC` register reads and `defmt::info!` banner only; clock init and actuator/arming paths untouched.
  - *Forecloses:* Reporting a RAM-only `Config` cache that cannot reflect actual `CFGR.SWS` / `PLL1` register state.
- **Option B:** Log `embassy_stm32::rcc::clocks(&p.RCC)` and `board.is_armed()`.
  - *Cost:* ~15 lines; simpler, but reads Embassy's in-RAM software table computed from `Config` rather than reading `pac::RCC` hardware registers.
  - *Blast radius:* Boot log only.
  - *Forecloses:* Hardware `RCC` register readback of `SWS` and `PLL1` dividers.
- **Adopter seam:** Bench Gate 1 logs `rcc_sws=<src> rcc_sysclk_hz=<hz> rcc_pll1_q_hz=<hz> ... armed=false` (matching updated `docs/hardware/bench-wiring.md:416`).

### Decision 3: Preserve signed archived proposal vs edit archive in place; tighten live wording & lock in no-fallback test
- **Option A (Recommended):** Keep `openspec/changes/archive/2026-11-22-fault-soak-m1-4a/proposal.md` immutable (preserving `Approved-by: Coby (2026-11-22) sha256:0e0ac68e5072`), reword all remaining live code comments, docs, and `openspec/specs/{fault-soak,firmware-bsp}/spec.md` (keeping cited Requirement headings intact or lockstep-updated so `ateam test-spec` stays green), clarify `#156` closed-not-planned status in `rc_link.rs:432` and `ark_h7.rs:1479`, and add a host test in `crates/bbnav/src/soak/fault.rs` confirming zero commands are sent before `ClockSync` lock.
  - *Cost:* Focused prose edits + ~25-line regression test.
  - *Blast radius:* Comments, docs, live specs, and one unit test; preserves audit integrity of archived approvals.
  - *Forecloses:* Mutating a signed historical archive record.
- **Option B:** Edit `openspec/changes/archive/2026-11-22-fault-soak-m1-4a/proposal.md:10` in place.
  - *Cost:* 1 line, but invalidates the recorded 2026-11-22 `sha256:0e0ac68e5072` approval digest on an archived change.
  - *Blast radius:* Alters historical approval record without changing current truth (`openspec/specs/`).
  - *Forecloses:* Immutable historical archive provenance.
- **Adopter seam:** Live specs (`openspec/specs/{fault-soak,firmware-bsp}/spec.md`) are canonical truth; all existing `// spec:` test citations remain valid.

### Decision 4: Remove `RTIC` references per `#50` owner ruling
- **Option A (Recommended):** Update `AGENTS.md:10` and `docs/ARCHITECTURE.md:15,29,65` to describe `embassy-executor` (`executor-thread` today; Embassy `InterruptExecutor` planned for the 4 kHz rate loop per `#50`; RTIC not adopted), preserving `AGENTS.md` size and `.agents/rules-index.md` parity (`ateam doctor --check`).
  - *Cost:* 4 lines across 2 files.
  - *Blast radius:* Documentation only.
  - *Forecloses:* Leaving the contradictory `Embassy + RTIC` claim in core architecture docs.
- **Option B:** Drop `RTIC` without mentioning `#50`'s planned `InterruptExecutor` split.
  - *Cost:* 4 lines, but omits the recorded `#50` preemption direction.
  - *Blast radius:* Documentation only.
  - *Forecloses:* Documenting the `#50` owner ruling where contributors look first.
- **Adopter seam:** Contributors see the actual Embassy executor architecture without chasing an unused RTIC crate.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, `#50`, and `docs/ARCHITECTURE.md` §5; zero vehicle control/safety behavior changes.
- **Evidence level:** All new checks are `modelled` (host `cargo test`, `cargo mutants`, compile-time RM0433 `const` assertions) and `compile-checked` (`bsp-ark-h7` / `bsp-lucid-h7` ELFs); live silicon boot-log printout and physical `< 2 ms` override latency remain unmeasured until run on bench hardware.
- **Clean-room provenance:** 100% first-principles `bbstack` / STM32 RM0433 register specification; zero GPLv3 sources.

## Migration Plan

1. Obtain proposal approval at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–5, pass `task verify` and cross-provider review, then archive `openspec/changes/honest-claims-48/` (Task 6). Rollback: `git revert` the squash commit.

## Open Questions

1. **Proposal approval (Decisions 1–4):** Confirm Option A on Decisions 1–4 (in-process simulation labels on `bbnav soak` / `bbnav fault-soak`; live `pac::RCC` register readback + `const` assertions + `board.is_armed()` in firmware boot logs; immutable historical 2026-11-22 archive while tightening all live comments/docs/specs and adding a no-true-time-fallback test; Embassy `executor-thread` + `#50` `InterruptExecutor` wording without `RTIC` in `AGENTS.md` / `docs/ARCHITECTURE.md`). No gate files are touched; approving the `ateam state spec-queue` digest clears `Hold: OPEN-Q proposal awaits owner approval`.
