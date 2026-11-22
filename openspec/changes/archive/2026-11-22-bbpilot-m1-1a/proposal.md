# Proposal: `bbpilot-m1-1a` — ARK FPV H7 480 MHz Runtime, Safe-Disarm Pin Split & 9-Channel Actuator Mapper

Track: `design` (touches MCU boot path in `firmware/bbpilot`, adds `actuator-pwm` spec capability, and modifies `firmware-bsp`)
Addresses: #4 (Parent epic: #3 — Milestone `M1.1a`)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: Coby (2026-11-22) sha256:a5e0375a04db

## Why

`firmware/bbpilot` (`src/main.rs:1-14`, `.cargo/config.toml:1-7`) is currently a stub binary with a spin-loop panic handler, legacy `-C target-cpu=cortex-m4`, no `-Tlink.x`/`-Tdefmt.x` linker scripts, no 480 MHz `STM32H743IIK6` PLL clock tree, and no board-support pin split (`src/bsp/mod.rs:1-14`), while `crates/bbcore` (`src/lib.rs:1-13`) lacks a pure `#![no_std]` actuator pulse-width/duty mapper to convert normalized commands into hardware-safe PWM compare ticks. Before IMU/Flash (`#5`) and UART (`#7`, `#8`) slices attach to the MCU, `bbpilot` must boot deterministically at `480 MHz` (`VOS0`) with `PE6` (`nARMED`) and all 9 timer outputs (`TIM5` Ch 1–4 on `PWM UART4` + `TIM8`/`TIM4` Ch 5–9 on `PWM EXTRA`) locked in a hard disarmed safe state.

## What Changes

- Add `#![no_std]`, `#![forbid(unsafe_code)]`, zero-alloc `bbcore::actuator` (`crates/bbcore/src/actuator.rs`) mapping normalized commands (`[0.0, 1.0]` unipolar motor throttle and `[-1.0, 1.0]` bipolar surface/servo) into microsecond pulse widths and timer compare duty counts, with `NaN`/`±Inf` rejection, saturation clamping, and a hard `armed == false` disarmed-safe interlock.
- Update `firmware/bbpilot/{Cargo.toml,.cargo/config.toml,src/main.rs}` to target `cortex-m7` with `-Tlink.x` and `-Tdefmt.x`, wire `embassy-executor` (`arch-cortex-m`, `executor-thread`), `defmt` + `defmt-rtt` + `panic-probe`, switch `embassy-stm32` from `time-driver-any` to `time-driver-tim15` (freeing `TIM2`/`TIM4`/`TIM5`/`TIM8`), and configure `16 MHz` HSE (`PH0`/`PH1`) -> `480 MHz` SYSCLK / `240 MHz` HCLK / `120 MHz` APB1–APB4 (`VoltageScale::Scale0`).
- Implement `firmware/bbpilot/src/bsp/ark_h7.rs` typed board initialization splitting active-low RGB LEDs (`PE3`/`PE4`/`PE5`), `PE6` (`nARMED`, high-Z `Flex` input when disarmed via external pull-up, driven LOW only when armed), and 9 direct hardware PWM outputs (`PI0`, `PH12`, `PH11`, `PH10` on `TIM5`; `PI5`, `PI6`, `PI7`, `PI2` on `TIM8`; `PD12` on `TIM4`) initialized strictly to disarmed pulse widths, while keeping `bsp-lucid-h7` (`src/bsp/lucid_h7.rs`) green via clean module gating in `src/bsp/mod.rs`.

## Capabilities

### New Capabilities
- `actuator-pwm`: Pure `#![no_std]` normalized-command to microsecond pulse-width and timer compare-tick mapping with non-finite rejection, saturation clamping, and hard disarmed-safe interlock (`bbcore::actuator`).

### Modified Capabilities
- `firmware-bsp`: Adds `ARK FPV` (`bsp-ark-h7`) `480 MHz` `VOS0` clock-tree initialization, `cortex-m7` + `defmt` ELF linking (`_start`/`Reset`), `PE6` (`nARMED`) high-Z disarm interlock, and 9-channel `TIM5`/`TIM8`/`TIM4` PWM safe-disarm initialization while preserving `bsp-lucid-h7` compile parity.

## Impact

- `crates/bbcore/src/{lib.rs,actuator.rs}` and `firmware/bbpilot/{Cargo.toml,Cargo.lock,.cargo/config.toml,src/main.rs,src/bsp/mod.rs,src/bsp/ark_h7.rs}`.
- Zero changes to `bbwire`, `bbcrsf`, `bbnav`, `bblink`, or `bbsim`; unblocks `#5` (`M1.1b`), `#7` (`M1.2b`), and `#8` (`M1.3b`).
