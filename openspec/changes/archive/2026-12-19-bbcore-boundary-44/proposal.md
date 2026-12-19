# Proposal: `bbcore-boundary-44` — Move IMU drivers and STM32 chip facts out of `bbcore`

Track: `design` (changes `bbcore` public surface, adds a workspace `#![no_std]` driver crate, touches safety-path and boot-path files `crates/bbcore/src/{actuator.rs,mux.rs}` and `firmware/bbpilot/src/**`, and updates three OpenSpec capabilities `imu-spi`, `actuator-pwm`, and `firmware-bsp`)
Addresses: #44
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:a576714c5049

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When engineers build or test sensor drivers and microcontroller hardware helpers:** the inertial sensor register drivers, board probe sequence, flash fault and erase state machines, and processor fault-guard models move out of the pure math library into a dedicated hardware-driver library that runs host tests in the workspace and links into firmware without adding any runtime dependency or changing how the vehicle probes sensors, saves settings, or handles faults.
- **When the microcontroller clock configuration changes:** the firmware clock tree and the three fixed serial sensor bus speeds derive from the same shared clock inputs checked across each supported board, unsupported bus-speed requests are rejected while actual hardware clock validation stays active, and the sensor driver itself knows only chip datasheet ceilings rather than board clock speeds, preventing silent clock drift without changing the current operating speeds or physical vehicle behavior.
- **When a board or mixer sizes the pulse-width actuator bank:** the core math library keeps its fixed board-neutral maximum channel capacity while the board driver's existing typed output array enforces the physical timer mapping at compile time, preserving zero output across all slots before parameters load and on unused slots afterward without adding a redundant per-board constant or changing physical actuator outputs.
- **When the crate boundary check enforces separation:** all microcontroller register constants, processor fault helpers, and board probe sequences leave the pure math library and the boundary ratchet tightens immediately, while the pin-named radio receiver setting stays untouched for the follow-up radio interface cleanup so the two changes do not collide and physical vehicle behavior does not change.

## Why

Issue `#44` flagged that `bbcore` — documented as pure math and deterministic state machines — carries ~1.3k production lines of `IIM-42653`/`LSM6DSV32X` SPI driver and `ARK FPV` probe logic (`crates/bbcore/src/imu.rs:59-1400`), `STM32H7` `SPI1` clock/prescaler logic duplicating `firmware/bbpilot/src/bsp/mod.rs:307`, `STM32H7` `FLASH_SR`/`FLASH_CR2`/`SCB->CFSR` fault and erase helpers (`crates/bbcore/src/param.rs:480-689,775-936`), Cortex-M7 stack-guard/RTT panic helpers (`crates/bbcore/src/actuator.rs:269-388`), and `ACTUATOR_CHANNELS = 9` documented as an `ARK FPV` count (`crates/bbcore/src/actuator.rs:9-10`).

## What Changes

- Add `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc workspace crate `crates/bbdrv` (depending on `bbcore`, consumed by `firmware/bbpilot`) containing:
  - `bbdrv::imu`: `IIM-42653` / `LSM6DSV32X` register maps, codecs, `ImuBus`, `ImuSession`, `ImuHealth`, and host golden-vector tests (preserving Tier-1 BSD-3 PX4 SPDX headers and updating `THIRD_PARTY_NOTICES` / `PROVENANCE.md`), with `ImuSession` passing chip datasheet SPI ceilings (`1 MHz` / `24 MHz` / `10 MHz`) rather than STM32 clock constants.
  - `bbdrv::stm32h7`: single shared `PLL1` VCO / `PLL1_Q` definition checked against each BSP's `HSE`/predivider/multiplier, the three fixed ARK `SPI1` targets derived from `PLL1_Q / 256`, `/ 8`, and `/ 16` (with a 3-ceiling mapper rejecting unsupported requests, retaining `stm32h7_spi_effective_hz` and actual-clock validation), `FLASH_SR`/`SCB->CFSR` flashword probe classifiers, Bank 2 Sector 6/7 `BankEraseTracker` + `FLASH_CR2`/`FLASH_SR2` helpers, and Cortex-M7 stack-guard / `defmt-rtt` panic-write models + host tests.
- Keep `bbcore::imu` to pure math/telemetry (`STANDARD_GRAVITY_M_S2`, `BoardRotation`, `ImuSample`, `ImuTelemetryTracker`), keep `ACTUATOR_CHANNELS = 9` as the core PWM capacity (renaming `ActuatorConfig::ark_fpv_default()` -> `unipolar_default()` and relying on ARK's existing typed `max_duties: [u32; ACTUATOR_CHANNELS]` array to check the physical TIM5/TIM8/TIM4 mapping at compile time), move `bbcore::mux`'s `ImuSession` test to `bbdrv`, leave `RcReceiverMode` / `ParamBlock::ark_fpv_default()` to `#52`, and ratchet `tools/boundary-baseline.txt` down via `tools/check_boundary.sh --update`.

## Impact

- `Cargo.toml`, new `crates/bbdrv/`, `crates/bbcore/src/{lib.rs,imu.rs,param.rs,actuator.rs,mux.rs}`, `firmware/bbpilot/{Cargo.toml,src/{main.rs,bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}}}`, `tools/boundary-baseline.txt`, `AGENTS.md`, `PROVENANCE.md`, `THIRD_PARTY_NOTICES`, `docs/ARCHITECTURE.md`, `openspec/specs/{imu-spi,actuator-pwm,firmware-bsp}/spec.md`.
- Gate files touched: `none` (`Taskfile.yml` and CI workflows unchanged; `crates/bbdrv` is verified on host by `cargo test --workspace` / `cargo clippy --workspace` and on `thumbv7em-none-eabihf` via `task check:firmware`).
