# Proposal: `honest-claims-48` — Align latency, soak, boot clock, and executor claims with evidence

Track: `design` (touches firmware boot path `firmware/bbpilot/src/{main.rs,bsp/{mod,ark_h7,lucid_h7}.rs}` and safety-path comments; updates two OpenSpec capabilities `fault-soak` and `firmware-bsp`)
Addresses: #48
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator runs the host soak commands:** both commands remain in the companion binary and explicitly label their output as an in-process simulation with no serial hardware I/O so simulated results cannot be mistaken for live bench runs; physical vehicle behaviour does not change.
- **When the flight controller boots and logs its startup banner:** the firmware reads its live hardware clock-control registers and live board arming flag to report register-derived clock frequencies and arming state rather than printing hardcoded literals; clock setup, arming interlocks, and physical vehicle behaviour do not change.
- **When someone reads specifications, hardware guides, or code comments:** unmeasured modelled latency bounds and host-only checks are qualified as modelled rather than proven or verified, already-resolved items are locked in with a regression test confirming no true-time fallback exists, and historical archived proposals remain unmodified to preserve their signed approval records; physical vehicle behaviour does not change.
- **When a developer checks the documented firmware executor model:** the architecture guide and agent engineering contract drop the unused real-time crate reference and state the approved Embassy executor plan; physical vehicle behaviour does not change.

## Why

Issue `#48` identified claims that ran ahead of hardware evidence. Later changes already resolved two parts on `main`: `#47` replaced the fault campaign's hand-encoded companion with `CompanionTrunkCore` (removing its true-time fallback; `#115` and `#116` also added distinct dead-producer outages and causal FIFO reply release), and `#49` replaced the self-defined DMA latency arithmetic test in `crates/bbcrsf/src/rc_link.rs`. Four concrete gaps remain:
- `crates/bbnav/src/main.rs:322-374` prints `bbnav soak: ... passed=true` and `bbnav fault-soak: ... ok=true` without indicating in-process simulation or absence of UART hardware.
- `firmware/bbpilot/src/main.rs:168-181` hardcodes `SYSCLK=480MHz, PLL1_Q=160MHz ... SAFE_DISARMED`, and `firmware/bbpilot/src/bsp/lucid_h7.rs:198` hardcodes `480MHz`, instead of reading `RCC` hardware registers and live `board.is_armed()`.
- Code comments, docs, and live specs still present modelled `< 2 ms` override latency or host-only checks without modelled qualification (`firmware/bbpilot/src/{rc.rs:15-16,main.rs:193-196,bsp/ark_h7.rs:1476-1479}`, `crates/bbcrsf/src/rc_link.rs:430-432,1163-1165`, `docs/{ROADMAP.md:20-21,BOOTSTRAP.md:19,hardware/bench-wiring.md:416,419,422,hardware/bench-verification-m1b.md:36}`, `openspec/specs/{fault-soak,firmware-bsp}/spec.md`).
- `AGENTS.md:10` and `docs/ARCHITECTURE.md:15,29,65` still say `Embassy + RTIC` despite `#50`'s standing owner ruling rejecting RTIC.

## What Changes

- Extract testable summary formatters for `bbnav soak` and `bbnav fault-soak` (`crates/bbnav/src/{soak.rs,soak/fault.rs,main.rs}`) prefixing `[SIMULATION / NO UART]: evidence=modelled transport=simulated_in_process`, add formatter unit tests plus a regression test confirming `run_fault_campaign` emits zero commands before `ClockSync` lock, and clarify `fault.rs` doc comments (10-cycle 10 s schedule, modelled only).
- Add live `STM32H743` `pac::RCC` register readback (`read_boot_clocks` + `const fn compute_boot_clocks` checked by RM0433 `const` assertions) in `firmware/bbpilot/src/bsp/mod.rs`, expose it on `Board` for both `bsp-ark-h7` and `bsp-lucid-h7`, and log live register-derived clock state and `board.is_armed()` in `main.rs` and `lucid_h7.rs`.
- Reword remaining modelled `< 2 ms` and unmeasured `"proves"`/`"verified"` wording in live code comments, docs, and `openspec/specs/{fault-soak,firmware-bsp}/spec.md` while keeping historical archived `openspec/changes/archive/2026-11-22-fault-soak-m1-4a/proposal.md` immutable.
- Drop `RTIC` in `AGENTS.md` and `docs/ARCHITECTURE.md` per `#50`'s owner ruling (`executor-thread` today; Embassy `InterruptExecutor` planned for 4 kHz).

## Impact

- `crates/bbnav/src/{main.rs,soak.rs,soak/fault.rs}`, `firmware/bbpilot/src/{main.rs,rc.rs,bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}}`, `crates/bbcrsf/src/rc_link.rs`, `crates/bbcore/src/param.rs` (1-line `// spec:` citation), `AGENTS.md`, `docs/{ARCHITECTURE.md,ROADMAP.md,BOOTSTRAP.md,hardware/bench-wiring.md,hardware/bench-verification-m1b.md}`, `openspec/specs/{fault-soak,firmware-bsp}/spec.md`. No gate files touched.
