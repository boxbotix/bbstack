# Design: `bbpilot-m1-1a`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `firmware/bbpilot/.cargo/config.toml:1-7` still sets `rustflags = ["-C", "target-cpu=cortex-m4"]` without `-C link-arg=-Tlink.x` or `-C link-arg=-Tdefmt.x`, so `cargo build` cannot link a bootable Cortex-M7 vector table (`_start`/`Reset`).
- `firmware/bbpilot/Cargo.toml:7-17` depends on `embassy-stm32 = { version = "0.6", default-features = false, features = ["rt", "time-driver-any", "exti", "memory-x"] }` with `default = ["bsp-ark-h7"]` (`stm32h743ii`) and `bsp-lucid-h7` (`stm32h743vi`), and lacks `embassy-executor`, `embassy-time`, `cortex-m`, `cortex-m-rt`, `defmt`, `defmt-rtt`, and `panic-probe`.
- `firmware/bbpilot/src/main.rs:1-14` and `firmware/bbpilot/src/bsp/mod.rs:1-14` contain only a spin-loop `#[panic_handler]` and `BOARD_NAME` constants; `git log -S 'ark_h7'` and `git log -S 'nARMED'` confirm no MCU pin split or clock setup exists yet (`0191e04`).
- `crates/bbcore/src/lib.rs:1-13` exports `ekf` and `mux` (`SafeEnvelope` at `crates/bbcore/src/mux.rs:114-167`), with no `actuator` module (`git log -S 'actuator'` shows doc-only mentions).
- `docs/BOOTSTRAP.md:13-25` pins `ARK FPV` (`STM32H743IIK6`) clocks (`16 MHz` HSE `PH0`/`PH1` -> `480 MHz` SYSCLK `VOS0`, `240 MHz` HCLK), `PE6` (`nARMED`, high-Z input when disarmed via external pull-up, driven LOW when armed), active-low RGB LEDs (`PE3`/`PE4`/`PE5`), Ch 1–4 on `TIM5` (`PI0`=`TIM5_CH4`, `PH12`=`TIM5_CH3`, `PH11`=`TIM5_CH2`, `PH10`=`TIM5_CH1` -> 8-pin JST-GH `PWM UART4` Pins 4–7), Ch 5–8 on `TIM8` (`PI5`..`PI7`, `PI2` -> 6-pin JST-SH `PWM EXTRA` Pins 1–4), and Ch 9 on `TIM4` (`PD12`=`TIM4_CH1` -> `PWM EXTRA` Pin 5).

## Goals / Non-Goals

**Goals:**
- Link a complete `thumbv7em-none-eabihf` (`cortex-m7`) ELF for `bsp-ark-h7` (`_start`/`Reset` vector table, `defmt`, `panic-probe`, zero linker warnings) while keeping `bsp-lucid-h7` green under `task verify`.
- Configure `480 MHz` SYSCLK (`PLL1`: `16 MHz` HSE / `1` * `60` = `960 MHz` VCO, `DIVP = 2`), `240 MHz` HCLK (`DIV2`), `120 MHz` APB1–APB4 (`DIV2`, `240 MHz` timer kernel clocks) under `VoltageScale::Scale0` (`SupplyConfig::LDO`), and initialize `PE6` (`nARMED`) + all 9 PWM outputs strictly in their disarmed safe state before enabling outputs.
- Provide pure `#![no_std]` `bbcore::actuator` mapping normalized unipolar (`[0.0, 1.0]`) and bipolar (`[-1.0, 1.0]`) setpoints to pulse widths (`us`) and timer compare ticks with `NaN`/`±Inf` rejection and hard disarmed override.

**Non-Goals:**
- `SPI1` IMU, `PB10` (`TIM2_CH3`) IMU heater PWM, or internal Flash parameter drivers (`#5` `M1.1b`).
- `UART7` (`bbwire`) or `USART6` (`bbcrsf`) drivers (`#7` `M1.2b`, `#8` `M1.3b`).
- Bidirectional DShot DMA & `UART4_RX_EXT` ESC telemetry (`Phase 3` `M3.2`).

## Decisions

### Decision 1: Disarmed Pulse-Width Convention & Channel Polarity in `bbcore::actuator` and `ark_h7`
- **Option A (Recommended): Configurable per-channel `ChannelProfile` (`UnipolarMotor { disarmed_us: 900, min_us: 1_000, max_us: 2_000 }` vs `BipolarServo { disarmed_us: 1_500, min_us: 1_000, center_us: 1_500, max_us: 2_000 }` vs `ZeroOutput { disarmed_us: 0 }`) at `400 Hz` (`2_500 us` period), defaulting `ark_h7` boot init to `UnipolarMotor` (`900 us` sub-idle disarmed pulse; `0 us` if `max_duty == 0`) with `PE6` `nARMED` high-Z.**
  - *Cost:* One small `#[derive(Clone, Copy)]` enum (`ChannelProfile`, 9-element array `[ChannelProfile; 9]`) instead of a single hardcoded scalar formula.
  - *Blast radius:* Self-contained in `crates/bbcore/src/actuator.rs` and consumed by `firmware/bbpilot/src/bsp/ark_h7.rs`.
  - *Forecloses:* Implicitly assuming every channel is an airborne ESC (supports Quad motors on `[0.0, 1.0]` AND Rover steering / USV twin-thrusters on `[-1.0, 1.0]` without rewriting `actuator.rs` in Phase 2).
  - *Adopter seam:* Callers pass `(armed: bool, cmd_norm: f32)` per channel; whenever `!armed || !cmd_norm.is_finite()`, `bbcore::actuator` ignores `cmd_norm` and emits `profile.disarmed_us()` (`900 us` sub-minimum ESC safe pulse for `UnipolarMotor`, `1_500 us` neutral for `BipolarServo`). If a caller forgets to check `armed`, the interlock still forces disarmed pulses.
- **Option B: Single fixed `[0.0, 1.0] -> [1_000, 2_000] us` formula returning `0 us` (0% duty / low line) whenever disarmed.**
  - *Cost:* Minimal code today, but requires breaking API changes in Phase 2 (`M2.3` Rover/Boat bipolar reversible ESCs & servos need `1_500 us` neutral).
  - *Blast radius:* Some PWM ESCs beep continuously or interpret `0 us` as signal-loss rather than explicit sub-idle disarmed (`900 us`), though `ARK FPV` `nARMED` (`PE6` high-Z) also gates output buffers if present.
  - *Forecloses:* Reversible surface thrusters and steering servos without a second mapper.

### Decision 2: Embassy Time-Driver Timer Selection vs `ARK FPV` Peripheral Map (`firmware/bbpilot/Cargo.toml`)
- **Option A: Switch `embassy-stm32` feature from `time-driver-any` to explicit `time-driver-tim15` (dedicated 16-bit APB2 timer unused on `ARK FPV`).**
  - *Cost:* 1-word feature change in `firmware/bbpilot/Cargo.toml`.
  - *Blast radius:* Reserves `TIM15` exclusively for `embassy-time`, leaving `TIM5` (Ch 1–4), `TIM8` (Ch 5–8), `TIM4` (Ch 9), AND `TIM2` (`PB10` `TIM2_CH3` IMU heater in `docs/BOOTSTRAP.md:18`) completely uncontested across both `bsp-ark-h7` and `bsp-lucid-h7`.
  - *Forecloses:* Using `TIM15` for user PWM (not routed to any `ARK FPV` actuator connector).
  - *Adopter seam:* Developers adding `PB10` IMU heater (`TIM2`) in `#5` or `TIM5`/`TIM8`/`TIM4` outputs in `#4` never collide with `embassy-stm32`'s hidden `time-driver-any` singleton (`TIM12` today, which could shift across `embassy-stm32` upgrades).
- **Option B: Keep `time-driver-any` in `firmware/bbpilot/Cargo.toml`.**
  - *Cost:* Zero Cargo.toml edits today (`embassy-stm32 0.6.0` `build.rs:34-43` currently picks `TIM12` on `STM32H743`).
  - *Blast radius:* Implicit timer claim depends on `embassy-stm32`'s internal priority table rather than an explicit board reservation.
  - *Forecloses:* Deterministic compile-time visibility of which hardware timer `embassy-time` owns.

### Decision 3: `bsp-lucid-h7` Parity Strategy in `firmware/bbpilot/src/{main.rs,bsp/}`
- **Option A: Provide a BSP-neutral `BspBoard` / `bsp::init()` contract where `ark_h7.rs` initializes the full 9-channel `TIM5`/`TIM8`/`TIM4` + `PE6` `nARMED` + RGB LED peripheral set on `bsp-ark-h7`, and `lucid_h7.rs` initializes the shared `480 MHz` STM32H743 clock tree + safe idle stub until Phase 3 (`M3.1`) maps Lucid H7 pins.**
  - *Cost:* ~30 lines in `firmware/bbpilot/src/bsp/lucid_h7.rs` marked with `// shortcut: clock-only BSP stub on Lucid H7, add Lucid pin map in Phase 3 M3.1`.
  - *Blast radius:* `main.rs` calls `bsp::init()` uniformly with zero `#[cfg]` spaghetti, and both `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7` link complete ELFs.
  - *Forecloses:* Accidentally driving `ARK FPV` Port-I/Port-H pins (`PI0`/`PH12`, absent on LQFP100 `STM32H743VIH6`!) when compiled with `bsp-lucid-h7`.
- **Option B: Gate all of `main.rs` behind `#[cfg(feature = "bsp-ark-h7")]` and leave `bsp-lucid-h7` as an empty `loop {}` entry point.**
  - *Cost:* Slightly fewer lines, but `bsp-lucid-h7` fails to exercise `embassy-executor`, `defmt`, or STM32H743 `480 MHz` RCC clock setup in `task check:firmware`.
  - *Blast radius:* `main.rs` diverges between board features.
  - *Forecloses:* Catching `embassy-executor` / RCC regressions on `bsp-lucid-h7` in CI.

## Risks / Trade-offs

- **[Risk] `PE6` (`nARMED`) momentarily glitching LOW during GPIO init** -> Mitigation: Construct `Flex::new(p.PE6)` and call `set_as_input(Pull::None)` while disarmed; transition to armed only by preloading `set_low()` and switching to push-pull output when `armed == true`, returning immediately to high-Z input (`set_as_input(Pull::None)`) on disarm.
- **[Risk] `SimplePwm` emitting a transient high pulse before compare registers are loaded** -> Mitigation: Load disarmed compare duty (`0` / `900 us` ticks via `bbcore::actuator`) on every `SimplePwmChannel` BEFORE calling `.enable()`, while `PE6` (`nARMED`) remains high-Z disarmed.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `bbpilot-m1-1a` (`proposal.md` + `design.md`) and clear the hold in `tasks.md`.
2. Implement `crates/bbcore/src/actuator.rs` + unit/boundary tests + `cargo-mutants` / `cp`+SHA-256 verification.
3. Implement `firmware/bbpilot` (`Cargo.toml`, `.cargo/config.toml`, `src/main.rs`, `src/bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}`), verify linked ELF symbols (`_start`, `Reset`) and zero linker warnings, archive `bbpilot-m1-1a`, pass `task verify`, and request Codex review.

## Open Questions

- **OPEN-Q-1 (Owner Ruling Requested — Decision 1, 2 & 3):** Confirm **Option A** across all three decisions:
  1. `ChannelProfile` (`UnipolarMotor` `900 us` disarmed / `1000..=2000 us` active + `BipolarServo` `1500 us` neutral / `1000..=2000 us` active) at `400 Hz` (`2_500 us`), with `ark_h7` booting all 9 channels disarmed (`900 us`) + `PE6` (`nARMED`) high-Z input;
  2. Explicit `time-driver-tim15` in `firmware/bbpilot/Cargo.toml` (keeping `TIM5`, `TIM8`, `TIM4`, and `TIM2` `PB10` IMU heater free);
  3. Clean `ark_h7.rs` + clock-initialized `lucid_h7.rs` (`// shortcut:` tagged for `M3.1` Lucid pinout) behind `bsp::init()`.
