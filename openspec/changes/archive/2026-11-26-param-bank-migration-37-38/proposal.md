# Proposal: Flash Bank Isolation, Disarmed Parameter Saves & Versioned Parameter Migration

Track: `design` (alters MCU Flash linker memory layout, parameter-sector erase/save gating on the safety path, and persistent calibration schema migration)
Addresses: #37, #38 (Parent epic: #30 — Pre-bench safety, wire-contract & firmware fault-path hardening)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-11-26) sha256:f124c4da8d30

## Decisions you are making by approving

- When a firmware build grows too large to fit inside the first internal Flash memory bank, the build fails at link time instead of spilling executable code into the second Flash bank where saved parameters live, and any attempt to save parameters while the vehicle is armed is rejected immediately without touching Flash so a sector erase can never freeze an active control loop or trip the hardware watchdog.
- When updated firmware boots on a flight controller that already holds calibration from an older parameter version, every previously saved calibration and airframe setting is preserved and upgraded in memory with room for per-domain controller gains instead of erasing the board back to factory defaults, and when older firmware boots on a board written by a newer parameter version, it refuses to overwrite or format the newer data.
- When saving parameters on the single-owner flight controller, redundant multi-handle Flash comparison reads are either removed in favor of compile-time exclusive ownership or retained unchanged while preserving power-loss and memory-error recovery.

## Why

`firmware/bbpilot/build.rs:22,35-37` allows `FLASH` (`1792K`, `0x0800_0000..0x081C_0000`) to spill out of `STM32H743` Bank 1 (`1024K`) into Bank 2 Sectors 0..5, defeating dual-bank read-while-erase isolation against `Bank2ParamStorage` (`0x081C_0000..0x0820_0000`), while `Bank2EccFlash::erase` (`firmware/bbpilot/src/bsp/ark_h7.rs:1034-1036`) runs `embassy-stm32`'s blocking `128 KB` erase inside `critical_section` (`~1–2 s` modelled stall — freezing `USART6`, `TIM15`, and starving the `25 ms` `IWDG1` watchdog armed at `main.rs:187`), and `save_params_if_changed` (`ark_h7.rs:1553-1568`, `lucid_h7.rs:102-119`) does not refuse saves while armed (`#37`). Simultaneously, `crates/bbcore/src/param.rs:24-35,274-276` fixes `PARAM_RECORD_SIZE = 64` (`48 B` payload, `6 B` spare — too small for the `14+` `f32` controller gains in `crates/bbcore/src/mixer.rs:29-85`) and treats `version != 1` as corrupt, wiping calibration on schema bumps or downgrades (`#38`).

## What Changes

- Restrict `FLASH` in `firmware/bbpilot/build.rs` (and `FLASH_OVERFLOW_PROBE` in `main.rs:25`) strictly to Bank 1 (`1024K`, `<= 0x0810_0000`), reject armed parameter saves before touching Flash, and make Bank 2 sector erases safe under `IWDG1` (`OPEN-Q-1`).
- Upgrade `bbcore::param` to schema `v2` (`256 B` `32`-byte-aligned record with `240 B` payload holding per-domain controller gains + spare capacity), losslessly migrating `v1` (`64 B`) records on read and protecting unknown future versions (`version > 2`) from overwrite/format (`OPEN-Q-2`).
- Simplify `ParamStore` cursor checks per `OPEN-Q-3`.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `firmware-bsp`: Constrain firmware `FLASH` strictly to Bank 1 (`0x0800_0000..0x0810_0000`) and enforce disarmed-only, `IWDG1`-safe Bank 2 parameter persistence.
- `param-store`: Add `256`-byte `BBPM` `v2` capacity, lossless `v1 -> v2` up-migration, and read-only preservation when `version > PARAM_SCHEMA_VERSION`.

## Impact

- `crates/bbcore/src/{param.rs,mixer.rs}`, `firmware/bbpilot/{build.rs,src/main.rs,src/bsp/ark_h7.rs,src/bsp/lucid_h7.rs}`, `tools/check_firmware_elf.sh`, and `openspec/specs/{param-store,firmware-bsp}/spec.md`.
