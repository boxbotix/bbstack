# Design: `bbcore-boundary-44` — Move IMU drivers and STM32 chip facts out of `bbcore`

## Context

- `crates/bbcore/src/imu.rs:56-1400,1469-3029`: ~1.3k production lines of `IIM-42653`/`LSM6DSV32X` register maps, `ARK FPV` probe/rail-discharge sequence, `STM32H7_SPI1_KERNEL_HZ = 160_000_000` (`:68`), `IMU_PROBE_SPI_HZ = 625_000` (`:79`), `stm32h7_spi_effective_hz` (`:246`), `ImuBus`, and `ImuSession`, mixed with 4 pure math/state items (`STANDARD_GRAVITY_M_S2`, `BoardRotation`, `ImuSample`, `ImuTelemetryTracker`). `bbcore::param` uses only `BoardRotation` (`param.rs:17,165`); `bbpilot/src/main.rs:11-12,206` uses `ImuVariant` and `ImuTelemetryTracker`; `bbcore/src/mux.rs:2928-3036` has one unit test coupling `await_step_servicing_rc` to `ImuSession` and `STM32H7_SPI1_KERNEL_HZ`.
- `firmware/bbpilot/src/bsp/mod.rs:286-318`: `stm32h743_480mhz_clock_config` sets `divq: Some(PllDiv::DIV6)` (`960 MHz / 6 = 160 MHz` comment) independently of `STM32H7_SPI1_KERNEL_HZ` (`imu.rs:68`). `firmware/bbpilot/src/bsp/ark_h7.rs:582,634` guards `SPI1` requests against `STM32H7_SPI1_KERNEL_HZ`.
- `crates/bbcore/src/param.rs:480-689,775-936`: `BANK_ERASE_{SR,CR}_*`, `bank2_param_sector_{number,range}`, `build_bank_erase_cr`, `evaluate_bank_erase_sr`, `BankEraseTracker` (`:480-689`), and `STM32H7_FLASH_SR_*` / `STM32H7_SCB_CFSR_*` / `evaluate_stm32h7_flashword_probe` (`:775-936`). Production `ParamStore` (`param.rs:940-2760`) uses only generic `SlotReadFlash` / `SplitEraseFlash`; only `ark_h7.rs:15-22,836-1190` calls the STM32H7 helpers. `RcReceiverMode` (`param.rs:71-112`) is `#52`'s scope; `ParamBlock::ark_fpv_default()` (`param.rs:187`) is named in `openspec/specs/param-store/spec.md:7`.
- `crates/bbcore/src/actuator.rs:9-10,189,269-388,684-790`: `ACTUATOR_CHANNELS = 9` sizes `ActuatorConfig`, `DomainMixOutput` (`mixer.rs:324`), `SimState` (`bbsim/src/physics.rs:257`), and `PwmBank` (`ark_h7.rs:367`). `actuator.rs:269-388` also holds Cortex-M7 stack-guard (`STACK_GUARD_SIZE_BYTES`, `FAULT_EMERGENCY_STACK_BYTES`, `evaluate_stack_overflow_guard`) and `defmt-rtt` panic-write (`evaluate_rtt_panic_write`) helpers used only by `bsp/mod.rs:44` and `main.rs:29-38`, plus an RM0433 PWM counter test (`actuator.rs:714-790`).
- `tools/boundary-baseline.txt:1-9`, `tools/check_boundary.sh:6-7`, `Taskfile.yml:28-46`, `THIRD_PARTY_NOTICES:24`, `PROVENANCE.md:35`: baseline records `actuator.rs:26`, `imu.rs:72`, `lib.rs:4`, `mux.rs:5`, `param.rs:164`. `Taskfile.yml` is a protected gate file; `cargo test --workspace`, `cargo clippy --workspace`, and `task check:firmware` already cover any workspace crate depended on by `bbpilot`.

## Goals / Non-Goals

- **Goals:** Remove all STM32 register constants, SPI/IMU chip codecs, board probe sequences, and Cortex-M7/RTT helpers from `bbcore` while keeping every unit test host-runnable under `cargo test --workspace`; establish one compile-time-checked `PLL1_Q` / `SPI1` kernel clock definition; clarify `ACTUATOR_CHANNELS` vs board channel count; ratchet `tools/boundary-baseline.txt` down; keep zero gate files modified.
- **Non-Goals:** Rewriting `sample_1khz` for 4 kHz FIFO (`M6b` / `#50`); changing `RcReceiverMode` or `bbcrsf` (`#52`); deleting `bsp-lucid-h7` (`#54`, next slot); altering runtime SPI/Flash/PWM/mux behavior or `Taskfile.yml`.

## Decisions

### Decision 1: Host-testable `#![no_std]` driver crate `crates/bbdrv` vs moving into `firmware/bbpilot`
- **Option A (Recommended):** Add workspace crate `crates/bbdrv` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero heap, depends on `bbcore`, depended on by `firmware/bbpilot`) with `bbdrv::imu` (SPI codecs, `ImuBus`, `ImuSession`, `ImuHealth`) and `bbdrv::stm32h7` (PLL1_Q clock + SPI prescaler, Bank 2 erase tracker, `FLASH_SR`/`SCB->CFSR` flashword probe, Cortex-M7 stack/RTT models). Keep `bbcore::imu` to pure `STANDARD_GRAVITY_M_S2`, `BoardRotation`, `ImuSample`, and `ImuTelemetryTracker`. `bbdrv` compiles on `thumbv7em-none-eabihf` via `task check:firmware` without touching gate file `Taskfile.yml`.
  - *Cost:* 1 small `Cargo.toml` + module move + import updates in `bbpilot`; updates `AGENTS.md`, `PROVENANCE.md`, `THIRD_PARTY_NOTICES`, `docs/ARCHITECTURE.md`, and 3 OpenSpec specs.
  - *Blast radius:* Clean acyclic graph (`bbcore <- bbdrv <- bbpilot`); zero runtime behavior change; ~3,000 lines of host tests stay in `cargo test --workspace`.
  - *Forecloses:* Putting `bbdrv` in `Taskfile.yml` `check:nostd` in this PR (deferrable if ever desired without `bbpilot`).
- **Option B:** Move drivers and STM32 helpers directly into `firmware/bbpilot/src/`.
  - *Cost:* `firmware/bbpilot` is excluded from the host workspace (`Cargo.toml:11-13`) and pulls in `cortex-m-rt`/`embassy-stm32`, requiring a `lib.rs` split + heavy `#[cfg]` target gating to host-test.
  - *Blast radius:* Breaks workspace-wide `cargo test --workspace` / `clippy` coverage for IMU and Flash ECC tests.
  - *Forecloses:* Reusing host-testable chip drivers outside `bbpilot`.
- **Adopter seam:** Firmware/driver code imports IMU SPI drivers and STM32H7 helpers from `bbdrv::{imu,stm32h7}`; pure math/telemetry callers keep using `bbcore::{imu,param,actuator}`. Adding STM32/board symbols back to `bbcore` fails `task check:boundary`.

### Decision 2: Single `PLL1_Q` / `SPI1` kernel clock definition
- **Option A (Recommended):** Define `STM32H7_PLL1_VCO_HZ = 960_000_000`, `STM32H7_PLL1_Q_DIV = 6`, and `STM32H7_PLL1_Q_HZ = STM32H7_PLL1_VCO_HZ / STM32H7_PLL1_Q_DIV` (`160 MHz`) once in `bbdrv::stm32h7`, plus `stm32h7_spi_max_prescaled_hz(kernel_hz, max_hz)`. `bsp/mod.rs:307` derives `divq` directly from `STM32H7_PLL1_Q_DIV` (compile-time asserted against `PllDiv::DIV6` and `VCO = 960 MHz`); `bbdrv::imu::ImuSession` requests chip datasheet ceilings (`1 MHz`, `24 MHz`, `10 MHz`), and `ArkSpi1Bus::set_spi_frequency_hz` selects `stm32h7_spi_max_prescaled_hz(STM32H7_PLL1_Q_HZ, max_hz)` (`625 kHz`, `20 MHz`, `10 MHz`).
  - *Cost:* ~25 lines in `bbdrv::stm32h7` + ~10 lines in `bsp/{mod,ark_h7}.rs`.
  - *Blast radius:* Removes all STM32 clock constants from `bbcore` and `bbdrv::imu`; identical runtime clocks (`625 kHz` / `20 MHz` / `10 MHz`).
  - *Forecloses:* Separate hardcoded `625_000`/`20_000_000`/`160_000_000` literals drifting from `PLL1`.
- **Option B:** Keep `PLL1_Q` only in `bsp/mod.rs` and pass `kernel_hz` at runtime into `ImuSession`.
  - *Cost:* Keeps manual sync between `PllDiv::DIV6` and a separate `u32` constant, and leaks MCU kernel-clock plumbing into `ImuSession`.
  - *Blast radius:* Slightly larger `ImuSession` API surface.
  - *Forecloses:* Compile-time tie between `PLL1_Q` divider and host-tested SPI prescaler helpers.
- **Adopter seam:** Changing `STM32H7_PLL1_Q_DIV` updates both `RCC` `PLL1_Q` init and `ArkSpi1Bus` prescaler selection automatically.

### Decision 3: `ACTUATOR_CHANNELS` ownership (`bbcore` ceiling vs const-generic board property)
- **Option A (Recommended):** Keep `ACTUATOR_CHANNELS: usize = 9` in `bbcore::actuator` as a board-neutral fixed-capacity PWM bank ceiling (removing `ARK FPV` wording and renaming `ActuatorConfig::ark_fpv_default()` -> `unipolar_default()`), and declare `ark_h7::BOARD_PWM_CHANNELS: usize = 9` with `const _: () = assert!(BOARD_PWM_CHANNELS <= ACTUATOR_CHANNELS);` in `ark_h7.rs`. Matches `#54`'s standing ruling to defer multi-board abstractions until a second real board exists; legged vehicles already use `JointBus` (`MAX_JOINTS = 16`).
  - *Cost:* ~10 lines across `actuator.rs`, `ark_h7.rs`, and `actuator-pwm/spec.md`.
  - *Blast radius:* Minimal; zero churn in `mixer.rs`, `bbsim`, or `BootParamState`.
  - *Forecloses:* Compile-time `DomainMixOutput<N>` sizing for `> 9` PWM channels until a second PWM board exists.
- **Option B:** Make `ActuatorConfig<const N: usize>` / `DomainMixOutput<const N: usize>` const-generic over board channel count `N` and remove `ACTUATOR_CHANNELS` from `bbcore`.
  - *Cost:* Propagates `<const N: usize>` through `actuator`, `mixer`, `param`, `mux`, `bbsim`, and `bbpilot` for a single board.
  - *Blast radius:* Wide signature churn across 6 modules and dozens of tests.
  - *Forecloses:* Non-generic PWM bank types before a second PWM board defines the real seam.
- **Adopter seam:** New boards declare `BOARD_PWM_CHANNELS <= ACTUATOR_CHANNELS` and leave unpopulated channels `ZeroOutput`.

### Decision 4: Scope boundary with `#52` (`RcReceiverMode` / `ParamBlock::ark_fpv_default`)
- **Option A (Recommended):** Leave `RcReceiverMode` (`GhstHalfDuplexPc6`, etc.) and `ParamBlock::ark_fpv_default()` in `bbcore::param` untouched for `#52` (M2 slot 3), while dropping `bbcore/{imu,lib,mux,actuator}.rs` boundary lines to `0` and `param.rs` from `164` to only `#52`'s RC-mode lines (zero STM32 registers or board probe sequences in `bbcore`).
  - *Cost:* Zero collision with `#52` or `param-store/spec.md`.
  - *Blast radius:* Confined strictly to `#44`'s scope.
  - *Forecloses:* Removing `Pc6`/`Pc7` names before `#52` lands.
- **Option B:** Rename `RcReceiverMode` and `ParamBlock::ark_fpv_default()` inside `#44`.
  - *Cost:* Absorbs `#52` across `bbcrsf`, `bbcore`, `bbpilot`, and `param-store/spec.md`.
  - *Blast radius:* Crosses into `#52`'s `area:safety-path` RC wiring refactor.
  - *Forecloses:* Independent delivery of `#44` and `#52`.
- **Adopter seam:** `tools/boundary-baseline.txt` drops from `271` to `~20` `bbcore` lines (exclusively `#52`'s RC mode names), preventing any regression.

## Risks / Trade-offs

- **Standing rulings & safety path:** Preserves `#31`, `#32`, `#41`, `#50`, and `#54`; zero change to arming, authority, failsafe, or physical actuator outputs.
- **Evidence level:** All verification is `modelled` (host `cargo test --workspace`, scoped `cargo mutants`) and `compile-checked` (`task check:firmware` on `bsp-ark-h7` and `bsp-lucid-h7` ELFs); live hardware runs unchanged.
- **Clean-room provenance:** Preserves Tier-1 BSD-3 PX4 SPDX headers on `crates/bbdrv/src/imu.rs` and `crates/bbcore/src/imu.rs`; mirrors `crates/bbdrv/src/imu.rs` in `THIRD_PARTY_NOTICES` and `PROVENANCE.md` §2.3; zero GPLv3 sources.

## Migration Plan

1. Obtain proposal approval at the `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–5, pass `task verify` and cross-provider review, then archive `openspec/changes/bbcore-boundary-44/` (Task 6). Rollback: `git revert` the squash commit.

## Open Questions

1. **Proposal & design approval (owner/judge ruling needed):** Approve Decisions 1–4 as recommended — (1) new `#![no_std]` workspace crate `crates/bbdrv` (`bbdrv::{imu,stm32h7}`) without touching gate file `Taskfile.yml`, (2) single `STM32H7_PLL1_Q_HZ` definition in `bbdrv::stm32h7` driving both `bsp/mod.rs` `PLL1_Q` and `ArkSpi1Bus` while `bbdrv::imu` uses datasheet ceilings only, (3) keep `ACTUATOR_CHANNELS = 9` as a board-neutral `bbcore` PWM capacity ceiling with `ark_h7::BOARD_PWM_CHANNELS = 9` asserted `<= ACTUATOR_CHANNELS`, and (4) leave `RcReceiverMode`/`ParamBlock::ark_fpv_default()` for `#52`. Recommended: approve all four options at the `ateam state spec-queue` digest, clearing `Hold: OPEN-Q proposal awaits owner approval`.
