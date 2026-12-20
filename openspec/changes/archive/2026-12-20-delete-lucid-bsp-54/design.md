# Design: Delete Lucid H7 BSP stub and dual-BSP verification gate

## Context

- `firmware/bbpilot/Cargo.toml:22-25`: declares `default = ["bsp-ark-h7"]`, `bsp-ark-h7 = ["embassy-stm32/stm32h743ii"]`, and `bsp-lucid-h7 = ["embassy-stm32/stm32h743vi"]`.
- `firmware/bbpilot/src/bsp/lucid_h7.rs:1-207`: clock-only stub (`// shortcut:` at `:24`), no pin map, `ParamBlock::ark_fpv_default()` (`:186`), stub `emergency_safe_actuators()` (`:173-176`), `spawn_companion_trunk`/`spawn_rc_receiver` returning `false` (`:123-129`), and `bringup_sensors`/`step_imu_1khz` returning `None` (`:131-140`). `git log -S 'lucid_h7' --oneline` confirms it has only ever been carried as a compile-parity stub with zero bench or hardware pin commits.
- `firmware/bbpilot/src/bsp/mod.rs:3-25`: dual-feature `compile_error!` guards (`:3-9`), `ark_h7` and `lucid_h7` re-exports (`:11-23`), and `pub use bbcore::decode_vehicle_domain;` (`:25`), whose only callers in `firmware/bbpilot/` are `lucid_h7.rs:114,187` (`ark_h7.rs` uses `super::*` only for clock, reset cause, boot entropy, stack guard, and watchdog at `ark_h7.rs:1676-2057`).
- `Taskfile.yml:35-48` (**gate file** `:(top,literal)Taskfile.yml`): `check:firmware` description (`:36`) names `ARK H7 and Lucid H7`; commands at `:39`, `:45-48` check, build dev/release, and ELF-verify `--no-default-features --features bsp-lucid-h7`.
- `tools/check_firmware_elf.sh:41-45`: `--source-gates` verifies `defmt-rtt/disable-blocking-mode` on `--no-default-features --features bsp-lucid-h7`.
- `AGENTS.md:10,18,43`, `.agents/rules-index.md:10`, `.agents/rules/fmu-embassy.md:10`, `docs/BOOTSTRAP.md:47-51`, `docs/architecture/control-mux-and-protocols.md:10`: reference `bsp-lucid-h7` / `both BSP features`; `AGENTS.md:43` and `.agents/rules-index.md:10` must match verbatim (`ateam doctor --check`). `docs/ARCHITECTURE.md` and `docs/ROADMAP.md` already have zero `lucid` matches (cleaned in PR `#161`, `2c50865`).
- `openspec/specs/firmware-bsp/spec.md:4,8-19,29-58`: specifies `bsp-lucid-h7` and dual-BSP parity across five requirements; `git grep firmware-bsp` confirms tests in `crates/bbcore/src/{imu.rs,param.rs,actuator.rs}` cite the `SPI1`, `USART6`, `panic`/`HardFault`, `FLASH`, and `PE6` requirement titles (zero tests cite `Single-board STM32H7 feature selection and dual-BSP verification gate`).
- `tools/check_boundary.sh:6` and `tools/check_boundary_test.sh:20`: include `[Ll]ucid` in the crate-boundary ratchet regex and its scratch-tree regression test.

## Goals / Non-Goals

- **Goals:** Satisfy `#54` and the 2026-11-24 owner ruling by deleting `bsp-lucid-h7`, `lucid_h7.rs`, its `Taskfile.yml` / `tools/check_firmware_elf.sh` verification lines, and all remaining live doc/rule/spec references so every BSP target in `task verify` corresponds to a board with a real pin map (`ARK FPV` `bsp-ark-h7`).
- **Non-Goals:** Splitting generic STM32H743 code from `ark_h7.rs` (explicitly deferred by the 2026-11-24 owner ruling until a second real board exists), changing any `ARK FPV` hardware behavior, or altering `tools/check_boundary.sh`.

## Decisions

### Decision 1: Keep `bsp-ark-h7` as the default (sole) Cargo feature with a missing-feature `compile_error!` guard vs. remove the feature flag and hardcode `stm32h743ii`

- **Option A (Recommended):** Delete `bsp-lucid-h7` from `firmware/bbpilot/Cargo.toml:25`, delete `firmware/bbpilot/src/bsp/lucid_h7.rs`, remove the dual-board guard, `lucid_h7` re-exports, and unused `pub use bbcore::decode_vehicle_domain;` from `firmware/bbpilot/src/bsp/mod.rs:3-25`, and keep `default = ["bsp-ark-h7"]` (`bsp-ark-h7 = ["embassy-stm32/stm32h743ii"]`) with `#[cfg(not(feature = "bsp-ark-h7"))] compile_error!("Enable a supported board feature: `bsp-ark-h7` (default).");`.
  - *Cost:* Deletes 207-line stub and ~25 lines across manifest, `bsp/mod.rs`, build gate, rules, and docs.
  - *Blast radius:* Zero behavior change on `ARK FPV` (`bsp-ark-h7`) firmware (`PE6`, 9 PWM outputs, `HardFault`/`panic` safe-pins-first reset, `IWDG1`, `SPI1`, `UART7`, `USART6` untouched); bare `--no-default-features` fails deterministically in `stm32-metapac` (`No stm32xx Cargo feature enabled`), chip-only `--no-default-features --features embassy-stm32/stm32h743ii` triggers `src/bsp/mod.rs:4`'s `compile_error!`, and `--features bsp-lucid-h7` fails immediately in Cargo as an unknown feature.
  - *Forecloses:* Compiling a clock-only `STM32H743VI` placeholder ELF until real second-board hardware arrives.
- **Option B:** Remove `bsp-ark-h7` as a Cargo feature and enable `embassy-stm32/stm32h743ii` unconditionally in `[dependencies]`.
  - *Cost:* Breaks every existing `--features bsp-ark-h7` command across `Taskfile.yml`, `tools/check_firmware_elf.sh`, `docs/BOOTSTRAP.md`, and bench scripts (`docs/hardware/bench-hitl-soak-m1b.md`), and requires re-adding board feature selection when a second board arrives.
  - *Blast radius:* Unnecessary churn across bench instructions and deviates from the 2026-11-24 owner ruling ("Remove the `bsp-lucid-h7` feature").
  - *Forecloses:* Backwards-compatible `--features bsp-ark-h7` CLI invocations.
- **Adopter seam:** Default `cargo build` and `--features bsp-ark-h7` work identically; bare `--no-default-features` fails deterministically in `stm32-metapac` (and chip-only `--no-default-features --features embassy-stm32/stm32h743ii` hits `src/bsp/mod.rs:4`'s `compile_error!`); `--features bsp-lucid-h7` fails in Cargo. `bsp::decode_vehicle_domain` is removed (`bbcore::decode_vehicle_domain` stays unchanged). Doing nothing leaves `bsp-ark-h7` workflows unaffected.

### Decision 2: Retain `[Ll]ucid` in the pure-crate boundary ratchet (`tools/check_boundary.sh`) vs. delete it alongside the BSP target

- **Option A (Recommended):** Keep `[Ll]ucid` in `tools/check_boundary.sh:6` and its scratch-tree regression case in `tools/check_boundary_test.sh:20`, while removing `bsp-lucid-h7` from `Taskfile.yml:36,39,45-48`, `tools/check_firmware_elf.sh:41-45`, `AGENTS.md:10,18,43`, `.agents/rules-index.md:10`, `.agents/rules/fmu-embassy.md:10`, `docs/BOOTSTRAP.md:47-51`, `docs/architecture/control-mux-and-protocols.md:10`, `crates/bbdrv/src/stm32h7.rs:16,619`, and `openspec/specs/firmware-bsp/spec.md` (replacing the four requirements whose scenario titles named `bsp-lucid-h7` / `Dual-BSP` via `REMOVED` + `ADDED` — preserving `#44`'s `bbdrv::stm32h7` / `bbdrv::imu::ImuSession` requirement on `SPI1` — and updating the seven `// spec:` citations in `crates/bbdrv/src/{imu.rs,stm32h7.rs}` and `crates/bbcore/src/param.rs`).
  - *Cost:* Zero edits to `tools/check_boundary*.sh`; touches only the stub target, firmware gate, rules, docs, and spec.
  - *Blast radius:* Pure `no_std` crates (`bbcore`, `bbcrsf`, `bbwire`) remain protected against board-name leakage; `task check:firmware` runs ARK FPV dev + release ELF checks only.
  - *Forecloses:* Nothing.
- **Option B:** Also remove `[Ll]ucid` from `tools/check_boundary.sh:6` and `tools/check_boundary_test.sh:20`.
  - *Cost:* Extra unrequested edit outside `#54` scope.
  - *Blast radius:* Weakens the pure-crate boundary ratchet regression suite without benefit.
  - *Forecloses:* Catching accidental `Lucid` board-name leakage into `bbcore`/`bbcrsf`/`bbwire`.
- **Adopter seam:** `task check:firmware` and `tools/check_firmware_elf.sh --source-gates` verify only `bsp-ark-h7` (`dev` + `release`); `tools/check_boundary.sh` is unchanged.

## Risks / Trade-offs

- **Standing rulings:** Preserves `#31`, `#32`, `#41`, and `docs/ARCHITECTURE.md` § 5 with zero runtime behavior change on `ARK FPV`.
- **Evidence level:** Verification is `compile-checked` (`bsp-ark-h7` dev + release ELF builds and `tools/check_firmware_elf.sh` checks, plus negative checks confirming `--no-default-features` and `--no-default-features --features bsp-lucid-h7` fail deterministically) and host-tested (`task verify`, `ateam test-spec`, `ateam doctor --check`); no new hardware run is required because `ARK FPV` runtime code is unchanged.
- **Gate-file approval:** Modifying `Taskfile.yml` triggers the `.agents/protocol.md` § 4 *Gate files* owner-only gate: neither a coordinator nor a judge may approve this proposal or its merge under `"hold_my_beer": true`.

## Migration Plan

1. Obtain direct owner approval on `proposal.md`, `design.md`, and `specs/firmware-bsp/spec.md` at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–4, pass full `task verify` and required CI checks, and obtain cross-provider review (`Verdict: APPROVE`).
3. Archive `openspec/changes/delete-lucid-bsp-54/` (applying the `firmware-bsp` delta into `openspec/specs/firmware-bsp/spec.md` in one docs-only commit), merge `main` on coordinator release, obtain the owner's direct `gate-change-approved: <sha>` confirmation on the live head SHA, and arm auto-merge. Rollback: `git revert` the squash commit.

## Open Questions

- **Proposal re-approval after merging `#163` (`4fdb17a`, owner-only gate due to `Taskfile.yml`):** No scope decisions changed (the owner approved the Round-2 fix at `sha256:3f5eaaceffd8` on 2026-12-20). Merging `origin/main` (`4fdb17a`, `#163`) added `Provisioned UART7 trunk baud selection from ParamBlock on ARK FPV` to `openspec/specs/firmware-bsp/spec.md:89-94` with `bsp-lucid-h7` compile-parity wording (`Both bsp-ark-h7 and bsp-lucid-h7 link cleanly...`), which would remain as a contradictory live `bsp-lucid-h7` requirement and fail Task 8's archive grep check unless replaced. Added `REMOVED` + `ADDED` in `specs/firmware-bsp/spec.md` preserving every `#163` ARK obligation verbatim (removing only `bsp-lucid-h7`); the refreshed digest requires direct owner re-approval because `tasks.md` modifies gate file `Taskfile.yml` (**Recommended:** approve the updated digest as written).
