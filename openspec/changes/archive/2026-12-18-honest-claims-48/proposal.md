# Proposal: `honest-claims-48` — Align latency, soak, boot clock, and executor claims with evidence

Track: `design` (touches firmware boot path `firmware/bbpilot/src/{main.rs,bsp/{mod,lucid_h7}.rs}` and safety-path comments; updates two OpenSpec capabilities `fault-soak` and `firmware-bsp`)
Addresses: #48
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:473ac6407bb7

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator runs the host soak commands:** both commands remain in the companion binary and print one explicit in-process simulation and no-serial-hardware label on their existing summary lines, tested against actual command output so simulated runs cannot be mistaken for live bench runs; physical vehicle behaviour does not change.
- **When the flight controller boots and logs its startup banner:** the common startup banner logs the active clock source, live hardware clock-control register fields, nominal crystal input separately, and live board arming state directly rather than printing hardcoded frequency or disarmed literals, with no measured-frequency claim and without duplicate board clock literals; clock setup, arming interlocks, and physical vehicle behaviour do not change.
- **When someone reads specifications, hardware guides, or code comments:** unmeasured modelled latency bounds and host-only checks are qualified as modelled rather than proven or verified, the two host soak specification requirements keep their existing headings and test links while replacing their three disputed live scenario titles with simulated wording and adding an unlocked-to-locked command regression check, and historical archived proposals stay unmodified; physical vehicle behaviour does not change.
- **When a developer checks the documented firmware executor model:** the architecture guide and agent engineering contract drop the unused real-time crate reference and distinguish today's thread-mode executor from the planned interrupt executor; physical vehicle behaviour does not change.

## Why

Issue `#48` identified claims that ran ahead of hardware evidence. Later changes already resolved two parts on `main`: `#47` replaced the fault campaign's hand-encoded companion with `CompanionTrunkCore` (removing its true-time fallback; `#115` and `#116` added distinct dead-producer outages and causal FIFO reply release), and `#49` replaced the self-defined DMA latency arithmetic test in `crates/bbcrsf/src/rc_link.rs`. Four concrete gaps remain:
- `crates/bbnav/src/main.rs:322-374` prints `bbnav soak: ... passed=true` and `bbnav fault-soak: ... ok=true` without stating that both are in-process simulations with no UART I/O.
- `firmware/bbpilot/src/main.rs:168-181` hardcodes `SYSCLK=480MHz, PLL1_Q=160MHz ... SAFE_DISARMED`, and `firmware/bbpilot/src/bsp/lucid_h7.rs:198` hardcodes `480MHz`, instead of reading `RCC` hardware registers and live `board.is_armed()`.
- Live code comments, docs, and specs still carry unqualified `< 2 ms` latency claims or `"proves"`/`"verified"` wording for host-only checks (`firmware/bbpilot/src/{rc.rs:15-16,main.rs:193-196,bsp/ark_h7.rs:1476-1479}`, `crates/bbcrsf/src/rc_link.rs:430-432,1163-1165`, `docs/{ROADMAP.md:20-21,BOOTSTRAP.md:19,hardware/bench-wiring.md:416,419,422,hardware/bench-verification-m1b.md:36}`, `openspec/specs/{fault-soak,firmware-bsp}/spec.md`).
- `AGENTS.md:10` and `docs/ARCHITECTURE.md:15,29,65` still say `Embassy + RTIC` despite `#50`'s standing owner ruling rejecting RTIC.

## What Changes

- Add one explicit `IN-PROCESS SIMULATION / NO UART` label to existing `bbnav soak` and `bbnav fault-soak` summary output in `crates/bbnav/src/main.rs`, test both commands' actual CLI stdout (label, result, no serial path), add a `run_fault_campaign` regression test observing an unlocked scheduled command opportunity (zero commands) followed by a command after lock under nominal traffic, and clarify `fault.rs` doc comments.
- Log active clock source and relevant `RCC` register fields directly from typed `pac::RCC` reads (readiness, source, dividers, output enables, fractional settings, prescalers), nominal `HSE_FREQ_HZ` separately, and live `board.is_armed()` at `main.rs`'s common boot banner for both BSPs; drop `lucid_h7.rs`'s redundant `480MHz` literal; document Gate 1 field verification in `docs/hardware/bench-wiring.md:416` with no measured-frequency claim.
- Update `openspec/specs/fault-soak/spec.md` in place preserving both requirement headings and all 17 `// spec:` citations while using the three final live scenario titles `"Simulated CRSF override preempts companion within 1 modelled tick and the host campaign separates CRC noise from schema/direction mismatches"`, `"Simulated command-only outage checks Ping/Pong continuity and fails closed when skipped"`, and `"CLI soak checks simulated RTT, pre-blackout authority and a fresh blackout failsafe transition"`; correct the two disputed headings in `openspec/specs/firmware-bsp/spec.md` (updating 1 citation at `crates/bbcore/src/param.rs:3666`); reword remaining live comments/docs; keep `openspec/changes/archive/2026-11-22-fault-soak-m1-4a/proposal.md` immutable; drop `RTIC` in `AGENTS.md` and `docs/ARCHITECTURE.md` per `#50`.

## Impact

- `crates/bbnav/src/{main.rs,soak/fault.rs}`, `crates/bbnav/tests/`, `firmware/bbpilot/src/{main.rs,rc.rs,bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}}`, `crates/bbcrsf/src/rc_link.rs`, `crates/bbcore/src/param.rs` (1-line citation), `AGENTS.md`, `docs/{ARCHITECTURE.md,ROADMAP.md,BOOTSTRAP.md,hardware/bench-wiring.md,hardware/bench-verification-m1b.md}`, `openspec/specs/{fault-soak,firmware-bsp}/spec.md`. No gate files touched.
