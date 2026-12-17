# Proposal: Record M1b hardware-dependent verification checklist results (#56)

Track: `quick` (records bench, schematic, and `x86_64` vs `aarch64` simulation verification evidence in `docs/hardware/bench-verification-m1b.md` linked from `docs/hardware/bench-wiring.md`, plus focused follow-up issues; adds no spec Requirement, modifies zero `openspec/specs/` capabilities, adds no exported surface, and touches no code, boot path, durability/ack behavior, gate file, or safety-path file)
Addresses: #56
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:8bb09efc7b9f

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a suspected hardware-dependent checklist item confirms a failure or an open architectural choice:** record the measured bench or schematic result, file a focused issue for each confirmed failure, and record the silicon-revision and cache decisions with their evidence instead of changing flight-controller safety firmware inside this verification checklist change.
- **When validating internal flash error recovery and sector erase timing on the attached bench flight controller:** run targeted temporary probes against the parameter flash area (which today holds only untouched factory firmware data), use the existing healthy companion trunk for timing where sufficient without redeploying the companion or running separate ground-station telemetry gates, record any measured faults or resets honestly, and restore the flight controller cleanly afterward.
- **When a checklist item depends on physical two-wire radio hardware that is not on the bench:** per the owner's binding scope ruling, record the existing single-wire radio evidence separately, move all physical two-wire radio bench verification items out of this checklist into a dedicated post-minimum-viable-product backlog issue, and close this checklist once every remaining non-two-wire item has a recorded bench, schematic, or simulation result (keeping the checklist open if any remaining item such as the arming-pin schematic topology cannot be verified).

## Why

Issue #56 lists ten suspected hardware-dependent items from the 2026-11-24 whole-repo review (`fc87269`). Initial bring-up (`3ee60e4`, 2026-12-12) settled `GHST` `55.5 Hz` freshness/DMA and `ClockSync` jitter and confirmed `Rev V` silicon on the bench unit. On 2026-12-17 the owner ruled (recorded on PR #152): `"i do not have an elrs radio so we need to move anything elrs related to backlog - it is not a priority for mvp"`. Moving physical `ELRS` / 2-wire `CRSF` bench items to a dedicated post-MVP backlog issue leaves the remaining non-ELRS items for `#56`: full-duplex `USART6` TX open-drain pull-up margin (`ark_h7.rs:1589-1602`), `PE6` (`nARMED`) schematic trace, runtime `DBGMCU` `REV_ID` decision (`bsp/mod.rs:208-244`), deliberate Bank 2 torn-write ECC probe validation (`ark_h7.rs:980-1118`), non-masking Bank 2 sector erase duration vs `TIM15` (`ark_h7.rs:884-978`), D-cache / MPU non-cacheable DMA region & `UART7` `align(32)` decision (`ark_h7.rs:1343`, `bsp/mod.rs:94-125`), and `x86_64` vs `aarch64` `bbsim` float determinism (`crates/bbsim/src/physics.rs:135-199,315,510,726`).

## What Changes

- Run targeted temporary uncommitted probes on the bench `ARK FPV` for Bank 2 `DBECCERR2` torn-write recovery (`ark_h7.rs:980-1118`) and non-masking Bank 2 `128 KB` sector erase timing vs `TIM15` / `IWDG1` (`ark_h7.rs:884-978`), using the existing healthy trunk for timing where sufficient, reporting the measured timing difference, uncertainty, and any resets or faults, and restoring the bench flight controller cleanly afterward.
- Trace `nARMED` (`PE6`) on the `ARK FPV` schematic, cite the sheet and connected circuitry, and record what it gates; keep the item open (and switch PR #152 from `Closes #56` to `Addresses #56`) if the topology cannot be verified.
- Record the `GHST` evidence separately and move all physical `ELRS` / 2-wire `CRSF` bench verification items (receiver swap, `300 ms`/`150 ms` freshness & RF-loss observations, and `250`/`500 Hz` DMA stress with idle wakeup and latency) out of `#56` into a dedicated post-MVP backlog follow-up issue per the 2026-12-17 owner ruling.
- Compare the same fixed `bbsim` simulation inputs on `x86_64` and `aarch64` and record deltas for the three domains (`Quadcopter`, `Rover`, `SurfaceBoat`).
- Publish the checklist record in `docs/hardware/bench-verification-m1b.md`, link the checklist report from `docs/hardware/bench-wiring.md`, post the evidence update on `#56`, file a focused issue for each confirmed failure, and record the revision (`DBGMCU` `REV_ID`) and cache (`D-cache` / `MPU` / `UART7` `align(32)`) decisions with their evidence.
- Out of scope: blanket CM5 redeployment, live Gate 4 run or Gate 1–4 refresh, permanent golden regression baselines, or editing Rust code, `openspec/specs/**`, or gate files.

## Capabilities

- Modified capabilities: none (`skip_specs: true`).

## Impact

- Modified/added files: `docs/hardware/bench-verification-m1b.md`, `docs/hardware/bench-wiring.md`.
- Gate files touched: none.
