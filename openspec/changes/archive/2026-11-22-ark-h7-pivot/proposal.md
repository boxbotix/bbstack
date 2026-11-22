# Proposal: `ark-h7-pivot` — Pivot Phase 1 Firmware BSP & Verification Gates to ARK FPV H7 + Just A Pi

Track: `design` (modifies `Taskfile.yml` firmware verification gate and `firmware/bbpilot` default BSP target)
Addresses: #3 (Phase 1 Epic — Bench Link & ARK FPV H7 Bring-Up)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: Coby (2026-11-22) sha256:8431b72ce3dd

## Why

Pixracer R12/R15 (`STM32F427VIT6`) hardware is unavailable at retail, leaving `firmware/bbpilot/Cargo.toml` (`default = ["bsp-pixracer-f4"]`), `Taskfile.yml` (`check:firmware`), `docs/{ARCHITECTURE,BOOTSTRAP,ROADMAP}.md`, and Phase 1 issues (`#3`–`#9`) pointing at an unobtainable MCU (`STM32F427`), obsolete SPI sensors (`MPU-9250`, `ICM-20608-G`), and an external SPI FRAM (`FM25V02A`). Pivoting now — before Slice 1 (`#4`) writes any MCU peripheral code — standardizes both bench and field hardware on NDAA-compliant, connectorized **`ARK FPV` (`STM32H743IIK6`, `bsp-ark-h7`) + `ARK Just A Pi` (`Raspberry Pi CM5`)** with zero throwaway code and zero-debt portability to `ARK Just A Jetson` (Orin).

## What Changes

- Retire `bsp-pixracer-f4` (`embassy-stm32/stm32f427vi`) in `firmware/bbpilot/Cargo.toml` and `firmware/bbpilot/src/bsp/mod.rs`, promote `bsp-ark-h7` (`embassy-stm32/stm32h743ii`) to `default`, retain `bsp-lucid-h7` (`embassy-stm32/stm32h743vi`) as the alternate H7 target, and guard single-BSP selection in `bsp/mod.rs`.
- Update `Taskfile.yml` (`check:firmware`), `AGENTS.md`, and `.agents/rules/fmu-embassy.md` so `task verify` checks both `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7`.
- Replace Pixracer F4 + Pi 4 pinouts and milestone hardware in `docs/{BOOTSTRAP,ARCHITECTURE,ROADMAP}.md` with verified `ARK FPV` (`STM32H743IIK6`) connector/pin mappings (`8-pin JST-GH PWM UART4` Ch 1–4 + `VBAT`/`CURR`/`UART4_RX`, `6-pin JST-SH PWM EXTRA` Ch 5–9 + `GND`, `SPI1` `IIM-42653`/`LSM6DSV32X`, `UART7` `TELEM`, `USART6` `RC`) and the 5-wire `TELEM` <-> `Just A Pi` `UART3` null-modem crossover + Pin 1 `5V` isolation rule.

## Capabilities

### New Capabilities
- `firmware-bsp`: Board-support feature gating, single-target selection invariants, and verification gate targets for `firmware/bbpilot` (`bsp-ark-h7` default, `bsp-lucid-h7` alternate) and `ARK FPV` <-> `ARK Just A Pi` hardware bootstrap contracts.

### Modified Capabilities

## Impact

- `firmware/bbpilot/{Cargo.toml,src/bsp/mod.rs}`, `Taskfile.yml`, `AGENTS.md`, `.agents/rules/fmu-embassy.md`, and `docs/{ARCHITECTURE,BOOTSTRAP,ROADMAP}.md`.
- Zero changes to `crates/{bbcore,bbwire,bbcrsf,bbnav,bblink,bbsim}`, zero conflict with in-flight PR #13 (`#9` `M1.4a`), and GitHub Issues `#3`–`#9` align directly to `ARK FPV` + `ARK Just A Pi`.
