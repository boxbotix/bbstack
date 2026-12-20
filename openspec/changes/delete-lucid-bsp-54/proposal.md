# Proposal: Delete Lucid H7 BSP stub and dual-BSP verification gate

Track: `design` (modifies gate file `Taskfile.yml`, touches safety-path and boot-path files `firmware/bbpilot/src/bsp/{mod.rs,lucid_h7.rs}`, and updates `openspec/specs/firmware-bsp/spec.md`)
Addresses: #54
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by: cglusky (2026-12-20) sha256:0e739aa3ad36

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When building, checking, or booting the flight controller firmware:** the placeholder second board target is removed while the primary flight controller target remains the sole default build target, so the physical flight controller behaves identically on every vehicle (keeping the hardware arming line released, all nine outputs low at boot, and all emergency safe-pin shutdown paths unchanged) while builds with no board selected still refuse to compile and attempts to build the deleted placeholder target fail immediately.
- **When running repository verification checks and reading project guides:** firmware build and binary verification run only for the real flight controller board instead of also building the deleted placeholder target, while the source-boundary check keeps blocking board names from leaking into pure control libraries; no vehicle behavior changes.

## Why

The 2026-11-24 owner ruling on `#54` decided to delete the `bsp-lucid-h7` placeholder target now and defer splitting generic STM32H743 code from ARK wiring until a second real board exists:
- `firmware/bbpilot/src/bsp/lucid_h7.rs` (207 lines) is a clock-only stub (`// shortcut:` at `:24`) with no hardware pins, ARK defaults, stubbed no-op sensor/trunk/RC hooks, and a stub `emergency_safe_actuators()` that masks interrupts without driving pins.
- Keeping `bsp-lucid-h7` forces `task check:firmware` (`Taskfile.yml:36-48`) and `tools/check_firmware_elf.sh:41-45` to compile, link, and verify a stub ELF that describes no real hardware.
- Every BSP target in `task verify` must correspond to a board with a real pin map (`#54` DoD).

## What Changes

- Delete `firmware/bbpilot/src/bsp/lucid_h7.rs` and remove the `bsp-lucid-h7` Cargo feature from `firmware/bbpilot/Cargo.toml`, keeping `bsp-ark-h7` as the default (sole) board feature.
- Update `firmware/bbpilot/src/bsp/mod.rs` to keep the missing-feature `compile_error!` guard for `bsp-ark-h7`, drop `lucid_h7` module/re-exports, and remove the now-unused `pub use bbcore::decode_vehicle_domain;` re-export.
- Remove `bsp-lucid-h7` check/build/ELF-verification commands from `Taskfile.yml` (gate file) and `tools/check_firmware_elf.sh`.
- Update `AGENTS.md` and `.agents/rules-index.md` in lockstep (`ateam doctor --check`), `.agents/rules/fmu-embassy.md`, `docs/BOOTSTRAP.md`, `docs/architecture/control-mux-and-protocols.md`, and `openspec/specs/firmware-bsp/spec.md` (`docs/ARCHITECTURE.md` and `docs/ROADMAP.md` were already cleaned in PR `#161`).

Out of scope: splitting generic STM32H743 code from `ark_h7.rs` (deferred per 2026-11-24 owner ruling until a second real board exists), changing `ARK FPV` runtime/pin/safety behavior, or loosening `tools/check_boundary.sh`.

## Impact

- `firmware/bbpilot/{Cargo.toml,src/bsp/mod.rs,src/bsp/lucid_h7.rs}`, `Taskfile.yml` (**gate file**), `tools/check_firmware_elf.sh`, `AGENTS.md`, `.agents/rules-index.md`, `.agents/rules/fmu-embassy.md`, `docs/BOOTSTRAP.md`, `docs/architecture/control-mux-and-protocols.md`, `openspec/specs/firmware-bsp/spec.md`, plus 7 `// spec:` test citations in `crates/bbdrv/src/{imu.rs,stm32h7.rs}` and `crates/bbcore/src/param.rs` (and 2 `Lucid H7` comments in `crates/bbdrv/src/stm32h7.rs`).
