# Design: `bbcore-boundary-44` — Move IMU drivers and STM32 chip facts out of `bbcore`

## Context

- `crates/bbcore/src/imu.rs:56-1400,1469-3029`: ~1.3k production lines of `IIM-42653`/`LSM6DSV32X` register maps, `ARK FPV` probe/rail-discharge sequence, `STM32H7_SPI1_KERNEL_HZ = 160_000_000` (`:68`), `IMU_PROBE_SPI_HZ = 625_000` (`:79`), `stm32h7_spi_effective_hz` (`:246`), `ImuBus`, and `ImuSession`, mixed with 4 pure math/state items (`STANDARD_GRAVITY_M_S2`, `BoardRotation`, `ImuSample`, `ImuTelemetryTracker`). `bbcore::param` uses only `BoardRotation` (`param.rs:17,165`); `bbpilot/src/main.rs:11-12,206` uses `ImuVariant` and `ImuTelemetryTracker`; `bbcore/src/mux.rs:2928-3036` couples one test of `await_step_servicing_rc` to `ImuSession` and `STM32H7_SPI1_KERNEL_HZ`.
- `firmware/bbpilot/src/bsp/mod.rs:286-318` and `ark_h7.rs:547,582-606,621-647,747`: `stm32h743_480mhz_clock_config` sets `divq: Some(PllDiv::DIV6)` (`960 MHz / 6 = 160 MHz` comment) independently of `STM32H7_SPI1_KERNEL_HZ` (`imu.rs:68`). `ArkSpi1Bus` initializes `configured_hz = IMU_PROBE_SPI_HZ` at construction (`:747`) and rail cut (`:547`), uses it in `Spi::new` (`:582-606`) before `set_spi_frequency_hz` runs, and guards against `STM32H7_SPI1_KERNEL_HZ` (`:582,634`). Requesting raw `1_000_000 Hz` selects `DIV128` (`1.25 MHz > 1 MHz`) in `stm32h7_spi_effective_hz`.
- `crates/bbcore/src/param.rs:480-689,775-936`: `BANK_ERASE_{SR,CR}_*`, `bank2_param_sector_{number,range}`, `build_bank_erase_cr`, `evaluate_bank_erase_sr`, `BankEraseTracker` (`:480-689`), and `STM32H7_FLASH_SR_*` / `STM32H7_SCB_CFSR_*` / `evaluate_stm32h7_flashword_probe` (`:775-936`). Production `ParamStore` (`param.rs:940-2760`) uses only generic `SlotReadFlash` / `SplitEraseFlash`; only `ark_h7.rs:15-22,836-1190` calls the STM32H7 helpers. `RcReceiverMode` (`param.rs:71-112`) is `#52`'s scope; `ParamBlock::ark_fpv_default()` (`param.rs:187`) is named in `openspec/specs/param-store/spec.md:7`.
- `crates/bbcore/src/actuator.rs:9-10,189,269-388,684-790` and `ark_h7.rs:367,428-444`: `ACTUATOR_CHANNELS = 9` sizes `ActuatorConfig`, `DomainMixOutput` (`mixer.rs:324`), `SimState` (`bbsim/src/physics.rs:257`), and `ActuatorOutputs::max_duties: [u32; ACTUATOR_CHANNELS]` (`ark_h7.rs:367`), which already assigns a 9-entry TIM5/TIM8/TIM4 array at compile time (`ark_h7.rs:428-444`). `actuator.rs:269-388` also holds Cortex-M7 stack-guard and `defmt-rtt` panic helpers used only by `bsp/mod.rs:44` and `main.rs:29-38`, plus an RM0433 PWM counter test (`actuator.rs:714-790`).
- `tools/boundary-baseline.txt:1-9`, `tools/check_boundary.sh:6-7`, `Taskfile.yml:28-46`, `THIRD_PARTY_NOTICES:24`, `PROVENANCE.md:35`: baseline records `actuator.rs:26`, `imu.rs:72`, `lib.rs:4`, `mux.rs:5`, `param.rs:164`. `Taskfile.yml` is a protected gate file; `cargo test --workspace`, `cargo clippy --workspace`, and `task check:firmware` already cover any workspace crate depended on by `bbpilot`.

## Goals / Non-Goals

- **Goals:** Remove all STM32 register constants, SPI/IMU chip codecs, board probe sequences, and Cortex-M7/RTT helpers from `bbcore` while keeping every unit test host-runnable under `cargo test --workspace`; derive `PLL1_Q` and the three fixed ARK `SPI1` targets from one shared `PLL1` clock source verified across both BSPs; keep `ACTUATOR_CHANNELS = 9` as a board-neutral core PWM capacity checked by ARK's typed `max_duties` array; ratchet `tools/boundary-baseline.txt` down; keep zero gate files modified.
- **Non-Goals:** Adding a general fastest-rate SPI prescaler search; rewriting `sample_1khz` for 4 kHz FIFO (`M6b` / `#50`); changing `RcReceiverMode` or `bbcrsf` (`#52`); deleting `bsp-lucid-h7` (`#54`, next slot); altering runtime SPI/Flash/PWM/mux behavior or `Taskfile.yml`.

## Decisions

### Decision 1: Host-testable `#![no_std]` driver crate `crates/bbdrv` vs moving into `firmware/bbpilot`
- **Option A (Recommended):** Add workspace crate `crates/bbdrv` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero heap, depends on `bbcore`, depended on by `firmware/bbpilot`) with `bbdrv::imu` (SPI codecs, `ImuBus`, `ImuSession`, `ImuHealth`) and `bbdrv::stm32h7` (shared `PLL1` clock constants + 3-target SPI mapper + `stm32h7_spi_effective_hz`, Bank 2 erase tracker, `FLASH_SR`/`SCB->CFSR` flashword probe, Cortex-M7 stack/RTT models). Keep `bbcore::imu` to pure `STANDARD_GRAVITY_M_S2`, `BoardRotation`, `ImuSample`, and `ImuTelemetryTracker`. `bbdrv` compiles on `thumbv7em-none-eabihf` via `task check:firmware` without touching gate file `Taskfile.yml`.
  - *Cost:* 1 small `Cargo.toml` + module move + import updates in `bbpilot`; updates `AGENTS.md`, `PROVENANCE.md`, `THIRD_PARTY_NOTICES`, `docs/ARCHITECTURE.md`, and 3 OpenSpec specs.
  - *Blast radius:* Clean acyclic graph (`bbcore <- bbdrv <- bbpilot`); zero runtime behavior change; ~3,000 lines of host tests stay in `cargo test --workspace`.
  - *Forecloses:* Putting `bbdrv` in `Taskfile.yml` `check:nostd` in this PR (deferrable if ever desired without `bbpilot`).
- **Option B:** Move drivers and STM32 helpers directly into `firmware/bbpilot/src/`.
  - *Cost:* `firmware/bbpilot` is excluded from the host workspace (`Cargo.toml:11-13`) and pulls in `cortex-m-rt`/`embassy-stm32`, requiring a `lib.rs` split + heavy `#[cfg]` target gating to host-test.
  - *Blast radius:* Breaks workspace-wide `cargo test --workspace` / `clippy` coverage for IMU and Flash ECC tests.
  - *Forecloses:* Reusing host-testable chip drivers outside `bbpilot`.
- **Adopter seam:** Firmware/driver code imports IMU SPI drivers and STM32H7 helpers from `bbdrv::{imu,stm32h7}`; pure math/telemetry callers keep using `bbcore::{imu,param,actuator}`. Adding STM32/board symbols back to `bbcore` fails `task check:boundary`.

### Decision 2: Single `PLL1` clock source with fixed ARK `/256`, `/8`, `/16` SPI targets vs general prescaler search
- **Option A (Recommended):** Derive `STM32H7_PLL1_Q_HZ` (`160 MHz`) in `bbdrv::stm32h7` from the same `PLL1` inputs (`STM32H7_PLL1_VCO_HZ = 960_000_000`, `STM32H7_PLL1_Q_DIV = 6`) used to configure `RCC` in `bsp/mod.rs:286-318`, checking each BSP's `HSE`, predivider, and multiplier against the shared VCO (`16 MHz / 2 * 120` on ARK, `8 MHz / 1 * 120` on Lucid). Derive the three ARK targets directly from `STM32H7_PLL1_Q_HZ / 256` (`625 kHz` probe), `/ 8` (`20 MHz` `IIM-42653`), and `/ 16` (`10 MHz` `LSM6DSV32X`). Use the probe target at `ArkSpi1Bus` construction (`ark_h7.rs:747`) and rail reset (`ark_h7.rs:547`, used in `Spi::new` at `:582-606`). `bbdrv::imu::ImuSession` passes chip ceilings (`1 MHz`, `24 MHz`, `10 MHz`); `bbdrv::stm32h7` maps those three supported ceilings to the three derived targets, rejects unsupported requests, and retains actual-clock validation (`validate_spi_clock_hz`) and the existing `stm32h7_spi_effective_hz` model tested against independent `625 kHz`, `20 MHz`, `10 MHz`, and `1 MHz -> 1.25 MHz` rounding-trap expectations.
  - *Cost:* ~20 lines in `bbdrv::stm32h7` + ~10 lines in `bsp/{mod,ark_h7,lucid_h7}.rs`.
  - *Blast radius:* Removes all STM32 clock constants from `bbcore` and `bbdrv::imu`; keeps the exact specified rates (`625 kHz` / `20 MHz` / `10 MHz`) with zero general fastest-rate search.
  - *Forecloses:* Silently accepting arbitrary unmapped SPI ceilings or drifting `PLL1_Q` from `ArkSpi1Bus`.
- **Option B:** Add a general fastest-rate prescaler search (`max_prescaled_hz(kernel_hz, max_hz)`) or keep a separate `160 MHz` constant in `bsp/mod.rs`.
  - *Cost:* Adds a second prescaler algorithm for three fixed rates (or risks manual sync drift between `PllDiv::DIV6` and `SPI1`).
  - *Blast radius:* Unneeded prescaler policy surface or fragile manual duplication.
  - *Forecloses:* Explicit whitelist mapping of the three supported chip ceilings.
- **Adopter seam:** Changing `PLL1` inputs updates `RCC` and all three `SPI1` targets together; adding a fourth IMU ceiling fails closed until explicitly mapped.

### Decision 3: `ACTUATOR_CHANNELS = 9` core PWM capacity checked by ARK's typed `max_duties` array vs const-generic board property
- **Option A (Recommended):** Keep `ACTUATOR_CHANNELS: usize = 9` in `bbcore::actuator` as the board-neutral core PWM capacity (removing `ARK FPV` wording and renaming `ActuatorConfig::ark_fpv_default()` -> `unipolar_default()`), and rely on ARK's existing typed 9-entry `max_duties: [u32; ACTUATOR_CHANNELS]` array (`ark_h7.rs:367,428-444`) to check the physical TIM5/TIM8/TIM4 mapping at compile time (no redundant per-BSP `BOARD_PWM_CHANNELS` constant or `<=` assertion). Preserve zero output (`0 us` / `0` ticks) on all nine slots before parameter load (`all_zero_safe()`) and on unused slots thereafter (`domain_actuator_config`).
  - *Cost:* ~6 lines across `actuator.rs` and `actuator-pwm/spec.md`; zero extra constants.
  - *Blast radius:* Minimal; zero churn in `mixer.rs`, `bbsim`, `ark_h7.rs`, or `BootParamState`.
  - *Forecloses:* Compile-time `DomainMixOutput<N>` sizing for `> 9` PWM channels until a second real PWM board exists (`#54` ruling).
- **Option B:** Make `ActuatorConfig<const N: usize>` / `DomainMixOutput<const N: usize>` const-generic over board channel count `N` and remove `ACTUATOR_CHANNELS` from `bbcore`.
  - *Cost:* Propagates `<const N: usize>` through `actuator`, `mixer`, `param`, `mux`, `bbsim`, and `bbpilot` for a single concrete PWM board.
  - *Blast radius:* Wide signature churn across 6 modules and dozens of tests.
  - *Forecloses:* Non-generic PWM bank types before a second PWM board defines the real seam.
- **Adopter seam:** `bbcore` stays fixed-capacity (`9` slots) with zero-output defaults for pre-param and unused slots; ARK's typed `max_duties` literal fails to compile if channel wiring drifts.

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

1. Obtain proposal approval at the revised `ateam state spec-queue` digest, clearing Task 1's hold.
2. Execute Tasks 2–5, pass `task verify` and cross-provider review, then archive `openspec/changes/bbcore-boundary-44/` (Task 6). Rollback: `git revert` the squash commit.

## Open Questions

1. **Revised proposal & design approval (addressing judge ruling `#issuecomment-7870591539`, Ruling 1 of 3):** Decisions 2 and 3, Tasks 2 and 4, and the `actuator-pwm` / `firmware-bsp` spec deltas have been revised per items 2 and 3 of the ruling — removing the general SPI prescaler search in favor of one shared `PLL1` VCO/`PLL1_Q` source checked against each BSP's `HSE`/predivider/multiplier and three fixed ARK `/256`, `/8`, `/16` targets (probe target used at construction and rail reset, 3-ceiling mapper rejecting unsupported requests, actual-clock validation and `stm32h7_spi_effective_hz` tests retained), and removing `BOARD_PWM_CHANNELS` in favor of `ACTUATOR_CHANNELS = 9` core PWM capacity checked by ARK's existing typed `max_duties` array with zero output preserved on all nine pre-param slots and unused slots. Recommended: approve Decisions 1–4 at the new `ateam state spec-queue` digest, clearing `Hold: OPEN-Q proposal awaits owner approval`.
