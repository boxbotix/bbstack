# Proposal: Complete M1b hardware-dependent verification checklist (#56)

Track: `quick` (records bench, schematic, and cross-platform simulation verification evidence in `docs/hardware/` and a read-only determinism test in `crates/bbsim/src/physics.rs`, plus follow-up GitHub issues; adds no spec Requirement, modifies zero `openspec/specs/` capabilities, adds no exported surface, and touches no boot path, durability/ack behavior, gate file, or safety-path file)
Addresses: #56
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a suspected hardware-dependent checklist item reveals a firmware defect or an open architectural choice:** this work records the measured bench or schematic result and files a focused follow-up issue in the right milestone rather than modifying flight-controller safety firmware inside this verification checklist change, so hardware fixes go through their own safety-path design review.
- **When validating internal flash error recovery, sector erase timing, and live ground-station telemetry on the attached bench hardware:** this work updates the bench flight controller and companion computer to the current main branch, exercises deliberate torn-write recovery and sector erase timing against the parameter flash area (which today holds only untouched factory firmware data), runs the live ground-station telemetry gate, and leaves the bench flight controller restored to clean main firmware with freshly formatted default parameters.
- **When a checklist item requires physically swapping radio hardware on the bench (replacing the wired single-wire receiver with a two-wire receiver and powering its handset):** this work closes every remotely verifiable item now and splits the physical receiver-swap check into a dedicated bench-hands follow-up issue so the checklist and milestone closeout are not stalled waiting for a manual pigtail swap (choose the alternative if you want to pause here and swap the receiver on the bench first).

## Why

Issue #56 lists ten suspected hardware-dependent items from the 2026-11-24 whole-repo review (`fc87269`). Initial bring-up (`3ee60e4`, 2026-12-12) settled three items and partially measured two more, leaving eight open items for M1b closeout: two-wire ELRS/CRSF receiver freshness and DMA stress, full-duplex `USART6` TX open-drain pull-up margin (`ark_h7.rs:1589-1602`), `PE6` (`nARMED`) external hardware gating, runtime `DBGMCU` `REV_ID` check (`bsp/mod.rs:208-244`), deliberate Bank 2 torn-write ECC probe validation (`ark_h7.rs:980-1118`), non-masking Bank 2 sector erase duration vs `TIM15` (`ark_h7.rs:884-978`), D-cache / MPU non-cacheable DMA region & `UART7` `align(32)` (`ark_h7.rs:1343`, `bsp/mod.rs:94-125`), and cross-platform `bbsim` float determinism (`crates/bbsim/src/physics.rs:135-199,315,510,726`). Live bench hardware (`ARK FPV` on ST-LINK V3 + `ARK Just A Pi` CM5 at `bbnav.local`) and `bbops` M4.5 are now available.

## What Changes

- Flash clean `main` (`bbpilot`) to bench `ARK FPV` and deploy matching `main` `bbnav` to `bbnav@bbnav.local` CM5; run temporary uncommitted bench probe builds to measure Bank 2 `DBECCERR2` torn-write recovery (`ark_h7.rs:980-1118`) and non-masking `128 KB` sector erase duration vs `TIM15` / `25 ms` `IWDG1` (`ark_h7.rs:884-978`), then restore clean `main` `bbpilot` with valid `Loaded` `BBPM` v2 defaults.
- Run live Gate 4 bench telemetry verification (`bbnav trunk --mavlink-udp` ↔ `bbops` M4.5) and record updated Gate 1–4 status and `PE6` hardware-gating note in `docs/hardware/bench-wiring.md`.
- Measure `bbsim` multi-domain float determinism across `arm64` macOS, `aarch64` Linux (CM5), and `x86_64` Linux (CI) and add a deterministic cross-platform regression test in `crates/bbsim/src/physics.rs` citing `sitl-physics`.
- Publish the complete 10-item verification record in `docs/hardware/bench-verification-m1b.md` (linked from `docs/hardware/bench-wiring.md`) and post the summary comment on #56; file scoped follow-up issues for confirmed defects and deferred decisions (`USART6` 2-wire `CRSF` TX pull-up margin for M2.2, `DBGMCU` `REV_ID` check, Phase 3 MPU DMA pool + `UART7` `align(32)`, and physical 2-wire ELRS pigtail swap).
- Out of scope: modifying `firmware/bbpilot/src/**`, `crates/bbcore`, `crates/bbcrsf`, `crates/bbwire`, `openspec/specs/**`, or any gate file.

## Capabilities

- Modified capabilities: none (`crates/bbsim` test cites existing `sitl-physics / Deterministic fixed-timestep 6-DOF multi-domain SITL dynamics and USV crab-angle drift`).

## Impact

- Modified/added files: `docs/hardware/bench-verification-m1b.md`, `docs/hardware/bench-wiring.md`, `crates/bbsim/src/physics.rs`.
- Gate files touched: none.
