# Design: `param-bank-migration-37-38`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

Session `file:line` inventory (`git log -S` verified `save_params_if_changed` and `verify_cursor_current` both date to `f411c26`, with zero external callers on `save_params_if_changed`):
- `firmware/bbpilot/build.rs:6-8,22,35-37` & `firmware/bbpilot/src/main.rs:23-25`: `MEMORY_X` sets `FLASH : ORIGIN = 0x08000000, LENGTH = 1792K` (`<= 0x081C_0000`), letting `.text`/`.rodata`/`.data` LMA spill past Bank 1 (`0x0800_0000..0x0810_0000`, `1024K`) into Bank 2 Sectors 0..5 (`0x0810_0000..0x081C_0000`), defeating `STM32H743` dual-bank read-while-write isolation when Bank 2 Sectors 6 & 7 (`0x081C_0000..0x0820_0000`) erase or program.
- `firmware/bbpilot/src/bsp/ark_h7.rs:1030-1043,1059-1110,1553-1568` & `firmware/bbpilot/src/bsp/lucid_h7.rs:102-119`:
  - `Bank2EccFlash::erase` (`ark_h7.rs:1034-1036`) calls `embassy_stm32::flash::Bank2Region::erase`, which masks interrupts inside `critical_section` for the entire `128 KB` sector erase (`~1–2 s` modelled on `STM32H743`, stalling the executor, `USART6` `32 B` DMA ring, `TIM15`, and starving the `25 ms` `IWDG1` watchdog unleashed at `main.rs:187`).
  - `Board::save_params_if_changed` (`ark_h7.rs:1553-1568`, `lucid_h7.rs:102-119`) writes Flash before checking `self.is_armed()`, rather than refusing saves while armed or latching.
- `crates/bbcore/src/param.rs:24-35,121-297,715-780,825-935,1224-1328` & `crates/bbcore/src/mixer.rs:29-85`:
  - `PARAM_RECORD_SIZE = 64` (`PAYLOAD_BYTES = 48`, `6 B` spare at `buf[42..48]`) cannot fit the multi-domain controller gains in `mixer.rs:29-85` (`14+` `f32` scalars = `56+ B`).
  - `decode_record` (`param.rs:274-276`) rejects `version != 1` as `UnsupportedVersion`, which `scan_sector` (`:830`) counts as corrupt — wiping `v1` calibration to `CorruptUnrecovered` on upgrade to `v2`, and risking `format_with_defaults_ecc` (`:1297`) overwriting a newer `v3` store after firmware downgrade.
  - `verify_cursor_current` / `SlotFingerprint` (`param.rs:715-780`) performs `3` extra slot reads per save to guard against concurrent handles already prevented by `&mut F` ownership.

## Goals / Non-Goals

- **Goals:** Lock firmware `FLASH` strictly to Bank 1 (`1024K`); forbid armed parameter saves at the type/API boundary and prevent Bank 2 erases from masking interrupts or tripping `IWDG1`; introduce `256 B` `BBPM` `v2` records with lossless `v1 -> v2` migration, per-domain controller gain fields, and read-only protection when `version > 2`.
- **Non-Goals:** Over-the-wire runtime parameter tuning protocol (`MAVLink` `PARAM_EXT_*` / `bbwire` write commands remain Phase 2); bench timing measurements (recorded later under `#56`).

## Decisions

### Decision 1 (`OPEN-Q-1`): Bank 1 `FLASH` ceiling, disarmed-only save gate & `IWDG1`-safe Bank 2 erase (`#37`)
Both options shrink `FLASH` in `build.rs:22` to `1024K` (`ASSERT(... <= 0x08100000)` + `FLASH_OVERFLOW_PROBE = 1024 * 1024` in `main.rs:25`, verified by `tools/check_firmware_elf.sh`) and reject `save_params_if_changed` with `Err(ParamStoreError::BusyArmed)` whenever `self.is_armed()` or `sequencer.state() != ArmLatchState::Disarmed` (plus caller `mux_armed`).
- **Option A (Recommended): Disarmed-only saves + non-masking Bank 2 `FLASH_CR2` sector erase (`RM0433 §4.3.10`) without `critical_section`, plus async `erase_sector` / pre-compaction support.** Unlocking `FLASH_KEYR2` and starting `SER2`/`SNB2` (`6` or `7`)/`STRT2` takes `< 5 us`; polling `FLASH_SR2.QW2` outside `critical_section` (with `FLASH` strictly in Bank 1) lets Bank 1 code, `TIM15`, `USART6` DMA, and disarmed `1 kHz` `IWDG1` (`25 ms`) feeds run unhindered across a `1–2 s` erase. *Cost:* ~95 LoC in `ark_h7.rs` + `build.rs`. *Blast radius:* `firmware/bbpilot/{build.rs,src/main.rs,src/bsp/}`, `bbcore::param`. *Forecloses:* Firmware ELFs `> 1024 KB` (current `--release` ELF is `< 80 KB`).
- **Option B: Disarmed-only append-only runtime saves (`save_if_changed` returns `Err(SectorFullNeedsReboot)` if the active `128 KB` sector has `0` free slots after `512` saves, running `embassy-stm32` blocking `Bank2Region::erase` only at boot before `unleash_watchdog()`).** *Cost:* ~35 LoC. *Blast radius:* Same files, zero `pac::FLASH` register code. *Forecloses:* `> 512` saves per power cycle and leaves interrupts masked for `~1–2 s` during cold-boot erase.
- **Adopter seam:** `save_params_if_changed` requires disarmed state (`Err(BusyArmed)` otherwise); linker fails immediately if `.text`/`.rodata`/`.data` crosses `0x0810_0000`.

### Decision 2 (`OPEN-Q-2`): Versioned record layout, capacity & forward/backward compatibility (`#38`)
- **Option A (Recommended): Variable-stride `32`-byte-aligned slot scanner supporting `v1` (`64 B` record / `48 B` payload) and `v2` (`256 B` record / `240 B` payload = `8` flashwords, `512` slots per `128 KB` sector) in place, with lossless `v1 -> v2` up-migration and `UnsupportedNewerVersion` write-lock.** `scan_sector` advances by `12 + payload_len + 4` when a `32 B`-aligned `"BBPM"` slot has valid length (`48` for `v1`, `240` for `v2`, or any `32 B`-aligned `<= 1008 B` future record) and valid `CRC-32C`, stepping by `32 B` over corrupt flashwords. Reading a `v1` slot populates all `v1` calibration/policy fields verbatim and fills `v2` controller gains (`DomainGains` seeded from `mixer.rs:29-85` constants + `112 B` zeroed reserve) with **zero** boot Flash writes; subsequent saves append `256 B` `v2` slots. If the highest-generation valid `CRC-32C` record has `version > PARAM_SCHEMA_VERSION`, `ParamStore` returns `Err(UnsupportedNewerVersion { version, generation })` and `BootParamState` locks writes/formats (`save_if_changed` refuses to format or overwrite). *Cost:* ~160 LoC in `param.rs` + `mixer.rs`. *Blast radius:* `crates/bbcore/src/{param.rs,mixer.rs}`. *Forecloses:* Blindly formatting over newer schema versions on firmware rollback.
- **Option B: Fixed `256`-byte `v2` slot grid with one-time boot compaction from legacy `64`-byte `v1` sector into the alternate sector.** *Cost:* ~130 LoC. *Blast radius:* Same files. *Forecloses:* Zero-write boot on first `v1 -> v2` upgrade (triggers immediate sector erase/write during boot).
- **Adopter seam:** Adding future `v3` fields increments `PARAM_SCHEMA_VERSION` (or consumes `v2` zeroed reserve bytes) with a pure `from_v2` upgrader; downgrading firmware keeps Flash intact (`UnsupportedNewerVersion`) instead of wiping calibration.

### Decision 3 (`OPEN-Q-3`): Stale-writer fingerprinting (`verify_cursor_current`) in `bbcore::param` (`#38`)
- **Option A (Recommended): Remove `SlotFingerprint`, `verify_cursor_current` (`param.rs:715-780`), and `ParamStoreError::StaleWriter`, retaining `needs_rescan` recovery after partial/failed writes.** `&mut F` ownership already prevents concurrent writers on a single-MCU `Bank2Region`. *Cost:* Net `-80` LoC. *Blast radius:* `crates/bbcore/src/param.rs` + removing obsolete `StaleWriter` test. *Forecloses:* Detecting out-of-band external SWD Flash pokes mid-runtime without rebooting.
- **Option B: Keep `verify_cursor_current` and `StaleWriter` updated for variable `64 B`/`256 B` slot strides.** *Cost:* ~25 LoC. *Blast radius:* `param.rs`. *Forecloses:* Removing `3` extra Flash reads per save and ~90 LoC of state.
- **Adopter seam:** Single `ParamStore` owner per `NorFlash` region (enforced by Rust borrow checker on `&mut flash`).

## Risks / Trade-offs

- **[Bank 2 `FLASH_CR2` register sequence]** Under `OPEN-Q-1` Option A, `FLASH_CR2` unlock/erase sequence is `compile-checked` on host and `modelled` against `RM0433 §4.3.10` until bench Gate 1 runs (`#56`) -> Isolate the pure status-bit state machine in `bbcore::param` for host unit + mutation testing and verify `Bank 1`-only symbol addresses in `tools/check_firmware_elf.sh`.
- **[Future-version boot behavior]** When downgraded firmware encounters `version > 2`, it cannot parse unknown `v3` layout -> `BootParamState` keeps actuators at `all_zero_safe()` (`0 V` LOW) and refuses `format_with_defaults`, preserving the `v3` calibration until matching firmware is flashed.

## Migration Plan

1. Implement `v2` `256 B` `ParamBlock` (including `DomainGains` defaults matching `mixer.rs`), variable-stride `v1`/`v2`/newer-version scanner, `BusyArmed` / `UnsupportedNewerVersion`, and `OPEN-Q-3` cleanup in `bbcore::param`.
2. Tighten `firmware/bbpilot/build.rs` + `tools/check_firmware_elf.sh` to `1024K` Bank 1 (`<= 0x0810_0000`) and enforce disarmed-only + `IWDG1`-safe Bank 2 saves in `ark_h7.rs` / `lucid_h7.rs`.
3. Archive `param-bank-migration-37-38` and pass `cargo mutants` + `task verify`.

## Open Questions

- **`OPEN-Q-1` (Needs Owner Ruling):** Bank 2 erase & save gating — Option A (recommended: `1024K` Bank 1 ceiling + disarmed-only gate + non-masking Bank 2 `FLASH_CR2` erase safe under `25 ms` `IWDG1`) vs Option B (`1024K` Bank 1 ceiling + disarmed-only append-only runtime saves, deferring blocking sector erase to pre-`IWDG1` boot)?
- **`OPEN-Q-2` (Needs Owner Ruling):** Schema `v2` migration — Option A (recommended: zero-boot-write variable-stride `64 B` `v1` + `256 B` `v2` scanner with `DomainGains` and read-only protection for `version > 2`) vs Option B (fixed `256 B` grid with one-time boot compaction)?
- **`OPEN-Q-3` (Needs Owner Ruling):** Multi-writer fingerprint check — Option A (recommended: delete `verify_cursor_current` / `StaleWriter`) vs Option B (retain `verify_cursor_current`)?
