## 1. Design Approval Gate

- [x] 1.1 Owner approved `OPEN-Q-1` Option A, `OPEN-Q-2` Option A, and `OPEN-Q-3` Option A (`sha256:f124c4da8d30`) — Premise: `openspec/changes/param-bank-migration-37-38/proposal.md:6` and `openspec/changes/param-bank-migration-37-38/design.md:53-55`. Check: Owner stamps `Approved-by: coby (2026-11-26) sha256:f124c4da8d30` in `proposal.md` and removes this hold.

## 2. Versioned `BBPM` `v2` Schema, `v1 -> v2` Migration & Newer-Version Protection (`#38`, `OPEN-Q-2`, `OPEN-Q-3`)

- [x] 2.1 Upgrade `bbcore::param` to `PARAM_SCHEMA_VERSION = 2` (`256`-byte `32`-byte-aligned record / `240`-byte payload carrying `DomainGains` seeded from `mixer.rs` constants + zeroed spare capacity), implement lossless `v1` (`64`-byte) -> `v2` read migration, preserve unknown newer `CRC-32C`-valid versions (`version > 2`) read-only without formatting, add `ParamStoreError::BusyArmed`, and apply `OPEN-Q-3` cursor simplification — Premise: `crates/bbcore/src/param.rs:24-35,121-330,715-935,1224-1328` and `crates/bbcore/src/mixer.rs:29-85`. Check: `cargo test -p bbcore` and `check:nostd` pass; independent-oracle tests for `v1 -> v2` lossless upgrade, `version > 2` write refusal, and A/B compaction are shown able to fail via `cargo mutants`.

## 3. Bank 1 `1024K` Linker Ceiling & ELF Verification (`#37`, `OPEN-Q-1`)

- [x] 3.1 Constrain `FLASH` in `firmware/bbpilot/build.rs` and `FLASH_OVERFLOW_PROBE` in `firmware/bbpilot/src/main.rs` strictly to `STM32H743` Bank 1 (`0x0800_0000..0x0810_0000`, `1024K`) and assert zero Bank 2 code/rodata/LMA placement in `tools/check_firmware_elf.sh` — Premise: `firmware/bbpilot/build.rs:6-8,20-41`, `firmware/bbpilot/src/main.rs:20-25`, and `tools/check_firmware_elf.sh:60-120`. Check: `task check:firmware` passes for `bsp-ark-h7` and `bsp-lucid-h7`, and `RUSTFLAGS="--cfg bbpilot_link_overflow_probe" cargo build --release` fails to link at the `1024K` Bank 1 boundary.

## 4. Disarmed-Only Save Enforcement, `IWDG1`-Safe Bank 2 Erase & Archive (`#37`, `OPEN-Q-1`)

- [x] 4.1 Enforce disarmed-only parameter saves (`Err(ParamStoreError::BusyArmed)` when armed or arm-latch pending) across `ark_h7.rs` and `lucid_h7.rs`, implement the approved `OPEN-Q-1` `IWDG1`-safe Bank 2 erase strategy, archive `param-bank-migration-37-38`, and run full verification — Premise: `firmware/bbpilot/src/bsp/ark_h7.rs:1030-1110,1553-1568` and `firmware/bbpilot/src/bsp/lucid_h7.rs:102-119`. Check: Host unit/mutation tests on armed-save refusal and Bank 2 erase state machine + full `task verify` exit `0`.
