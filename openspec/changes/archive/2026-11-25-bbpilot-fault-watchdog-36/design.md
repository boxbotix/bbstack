# Design: `bbpilot-fault-watchdog-36`

Architect: `gemini` (`gemini-4-carbon`, `low`)

## Context

Session `file:line` inventory (`git log -S` checked on `ark_fpv_default` and `domain_actuator_config`):
- `firmware/bbpilot/src/main.rs:15` imports `panic_probe as _` (`firmware/bbpilot/Cargo.toml:21`). On panic, `panic-probe` masks interrupts and executes `UDF` into `cortex-m-rt`'s infinite `HardFault` loop while hardware timers keep driving their last `CCRx` compare values and `PE6` (`nARMED`) holds its last state.
- `firmware/bbpilot/src/bsp/ark_h7.rs:154-180,235-301,325-398` drives `PE6` (`nARMED`) and 9 PWM channels across `TIM5` (`PI0`, `PH12`, `PH11`, `PH10`), `TIM8` (`PI5`, `PI6`, `PI7`, `PI2`, `BDTR.MOE`), and `TIM4` (`PD12`). `firmware/bbpilot/src/bsp/lucid_h7.rs:92-169` is a compile-parity stub with no timer pins wired yet.
- `firmware/bbpilot/src/main.rs:58-202` configures zero `IWDG1` supervision (`embassy-stm32 0.6.0` exposes `embassy_stm32::wdg::IndependentWatchdog` backed by `~32 kHz` `LSI`). `ark_h7.rs:1653` calls `Bank2ParamStorage::init_bank2(p.FLASH)`, which on cold/blank Flash erases `2 x 128 KB` sectors inside a critical section (`~1–2 s` modelled stall before `#37` lands), and `main.rs:63` awaits `board.bringup_sensors()` (`~50–100 ms`).
- `ark_h7.rs:1634-1653` calls `ActuatorOutputs::new_disarmed(ActuatorConfig::ark_fpv_default(), ...)` **before** `Bank2ParamStorage::init_bank2`. `crates/bbcore/src/actuator.rs:195-200` (`ark_fpv_default`, introduced in `e7820db`) sets all 9 channels to `400 Hz` (`2_500 us`) / `900 us` `UnipolarMotor`, slamming `Rover`/`SurfaceBoat` servos before `ParamBlock` loads. `crates/bbcore/src/mixer.rs:214-234` (`domain_actuator_config`, introduced in `25c92b0`, zero callers in `firmware/bbpilot`) hardcodes `DEFAULT_PERIOD_US = 2_500 us` (`400 Hz`) even on `Rover`/`SurfaceBoat`.
- `firmware/bbpilot/Cargo.toml:1-32` defines no `[profile.dev]` or `[profile.release]`. `.cargo/config.toml:1-6` and `firmware/bbpilot/.cargo/config.toml:1-11` set neither `flip-link` (`docs/BOOTSTRAP.md:8`; absent locally and in `.github/workflows/ci.yml:22-45`) nor `[env] DEFMT_LOG`. `Taskfile.yml:35-40` runs `cargo check` (not `cargo build` ELF link), and neither `ark_h7.rs:1624` nor `lucid_h7.rs:157` calls `SCB::enable_icache()`.

## Goals / Non-Goals

- **Goals:** Force `PE6` high-Z + all 9 actuator pins `0 V` LOW within microseconds on `panic`/`HardFault` before `SCB::sys_reset()`; supervise the `1 kHz` `CommandMux` loop with `IWDG1` and log `RCC.RSR` reset causes on boot; keep pre-param boot outputs at `0 V` LOW across all domains and apply domain-appropriate post-param PWM (`400 Hz` Quad / `50 Hz` surface); add explicit Cargo profiles, `DEFMT_LOG`, `I-Cache`, stack-overflow trapping, and ELF link checks.
- **Non-Goals:** Refactoring blocking `Bank2` Flash erase (`#37`), `USART6` `ORE` framing counters (`#35`), `UART7` TX saturation telemetry (`#38`), or wiring `bsp-lucid-h7` physical timer pins.

## Decisions

### Decision 1 (`OPEN-Q-1`): Safe-pins-first `#[panic_handler]` & `HardFault` reset sequence
Both handlers first execute an inline `forbid(panicking)` register sequence (`cpsid i` -> `PE6` `MODER=Input, PUPDR=None` -> `TIM8.BDTR.MOE=0`, `TIM5/8/4` `CCER=0, CR1.CEN=0` -> `GPIOI/GPIOH/GPIOD` `BSRR` reset low, `OTYPER=PushPull`, `MODER=Output`).
- **Option A (Recommended): Bounded non-blocking `defmt::error!` in `#[panic_handler]` after safe-pins, zero logging in `HardFault`, then `dsb()` + `SCB::sys_reset()`.** Guarded by an `AtomicBool` re-entrancy latch so nested panics jump straight to `SCB::sys_reset()`; `defmt-rtt` uses default `NoBlockSkip`, so disconnected SWD probes never block. *Cost:* ~25 LoC. *Blast radius:* `firmware/bbpilot/src/{main.rs,bsp/}` + drop `panic-probe` dep. *Forecloses:* Hanging in `probe-rs` post-panic loop without reset.
- **Option B: Zero `defmt`/RTT writes in both `#[panic_handler]` and `HardFault` — immediate safe-pins + `SCB::sys_reset()`.** *Cost:* ~15 LoC. *Blast radius:* Same files. *Forecloses:* Capturing panic file/line over RTT before reset (only `RCC.RSR.SFTRSTF` on next boot indicates software reset).
- **Adopter seam:** Any new BSP actuator pin added in `bsp/` MUST be added to `bsp::emergency_safe_actuators()` (`pub unsafe fn` using raw `pac` writes, safe from any exception context). Doing nothing leaves a newly added pin floating/driven for the `< 5 us` window before `SCB::sys_reset()` completes.

### Decision 2 (`OPEN-Q-2`): Control-loop-only `IWDG1` supervision & cold-boot Flash window
- **Option A (Recommended): Unleash `IWDG1` (`25_000 us` = `25 ms`) immediately after `bsp::init()` + `bringup_sensors()` right before the `1 kHz` loop (`main.rs:108`), `pet()` only after `apply_actuators()` (`main.rs:144`), and set `DBGMCU.APB4FZ1.DBG_IWDG1 = 1` under `#[cfg(debug_assertions)]`.** `25 ms` is `25x` the `1 ms` reflex period and `> 12x` the `2 ms` `SPI1` `DRDY` fallback timeout (`ark_h7.rs:1100`). Outputs are already `0 V` LOW + `PE6` high-Z throughout pre-loop init. *Cost:* ~25 LoC. *Blast radius:* `main.rs`, `bsp/{mod.rs,ark_h7.rs,lucid_h7.rs}`. *Forecloses:* Catching a boot-time hang in `bringup_sensors()` before the loop starts.
- **Option B: Two-stage `IWDG1` — unleash at `2_000_000 us` (`2.0 s`) at top of `bsp::init()`, then tighten `PR`/`RLR` to `25_000 us` (`25 ms`) before the `1 kHz` loop.** *Cost:* ~45 LoC (`IWDG1.SR` `PVU`/`RVU` register-sync wait). *Blast radius:* Same files, coupled to `#37` cold `2 x 128 KB` Flash erase duration. *Forecloses:* Booting blank silicon if dual-sector `Bank2` erase exceeds `2.0 s` (`STM32H743` max sector erase spec can approach `2–4 s` across voltage/temp).
- **Adopter seam:** Never call `watchdog.pet()` from background tasks (`trunk`, `rc`, timers) or inside helper loops; any blocking operation `>= 25 ms` after `unleash()` resets the MCU (`RCC.RSR.IWDG1RSTF = 1`).

### Decision 3 (`OPEN-Q-3`): Pre-param `0 V` boot state & post-param domain PWM configuration
Before `ParamBlock` loads in `bsp::init()`, all 9 channels initialize with `ActuatorConfig::all_zero_safe()` (`ChannelProfile::ZeroOutput` -> `0 us` compare = constant `0 V` LOW, zero pulses) + `PE6` high-Z. `domain_actuator_config(domain)` (`crates/bbcore/src/mixer.rs:214-234`) is updated to set `period_us = 2_500` (`400 Hz`) for `Quadcopter` and `period_us = 20_000` (`50 Hz`) for `Rover`/`SurfaceBoat`.
- **Option A (Recommended): Reconfigure timers after `ParamBlock` loads to emit domain disarmed pulses (`Quadcopter`: `400 Hz`, Ch 1–4 `900 us` motor idle, Ch 5–9 `0 us`; `Rover`/`SurfaceBoat`: `50 Hz`, Ch 1–2 `1_500 us` neutral, Ch 3–9 `0 us`) while keeping `PE6` high-Z.** Timer reconfiguration parks `CNT = ARR` + `UG = 1` with `CCER = 0` before re-enabling outputs (`ark_h7.rs:265-282`). *Cost:* ~65 LoC across `bbcore` + `ark_h7.rs`. *Blast radius:* `bbcore::{actuator,mixer}`, `ark_h7.rs`. *Forecloses:* Completely unpowered/limp Rover steering servo after `ParamBlock` loads (`1_500 us` actively holds center).
- **Option B: Hold `0 us` (`0 V` LOW, zero pulses) on all 9 channels both pre-param AND whenever `!armed`, starting `400 Hz` / `50 Hz` pulses only on `armed == true` (guarded by `PreloadArmSequencer` before `PE6` asserts LOW).** *Cost:* ~50 LoC. *Blast radius:* `bbcore::actuator` disarmed semantics + tests, `ark_h7.rs`. *Forecloses:* Hobby PWM ESCs completing their `~1 s` `900 us`/`1_500 us` idle-detect chime before arming (first arm command sees ESC boot delay instead of immediate torque).
- **Adopter seam:** `ArkH7Bsp::init` callers never see `ark_fpv_default()` on non-quad vehicles; adding a new `VehicleDomain` requires specifying both channel profiles and `period_us` in `domain_actuator_config`. Doing nothing fails exhaustive `match domain`.

### Decision 4 (`OPEN-Q-4`): Stack-overflow fault protection, Cargo profiles, `DEFMT_LOG` & `I-Cache`
Both options add `[profile.dev]` / `[profile.release]` (`overflow-checks = false`, `codegen-units = 1`, `lto = "fat"` in release, `debug = 2`), `[env] DEFMT_LOG = { value = "info", force = false }`, `SCB::enable_icache()` (`D-Cache` kept **disabled** so `0x2400_0000` `AXISRAM` DMA buffers stay hardware-coherent), and `cargo build --release` ELF link checks for both BSPs in `Taskfile.yml`.
- **Option A: Configure `-C linker=flip-link` in `firmware/bbpilot/.cargo/config.toml` and install `flip-link` in `.github/workflows/ci.yml`.** Matches `docs/BOOTSTRAP.md:8`. *Cost:* ~15 LoC + external binary install. *Blast radius:* `firmware/bbpilot/.cargo/config.toml`, `.github/workflows/ci.yml` (shared CI workflow), developer workstation setup (`flip-link` is not currently installed locally). *Forecloses:* Zero-external-tool `cargo build` on fresh machines without `cargo install flip-link`.
- **Option B (Recommended): Zero-tool bottom-of-`AXISRAM` stack (`_stack_start` placed above `.bss`/`.data` via `memory.x` split or `MPU` `32 B` no-access guard region at stack floor in `bsp::init()`) + update `docs/BOOTSTRAP.md:8`.** Stack overflow immediately triggers `MemManage`/`BusFault` -> `HardFault` -> safe-pins + `SCB::sys_reset()` using stock `rust-lld` with zero external binary in dev or CI. *Cost:* ~40 LoC in `build.rs` + `bsp/`. *Blast radius:* Confined to `firmware/bbpilot` + `docs/BOOTSTRAP.md` (zero `.github/workflows/ci.yml` edits). *Forecloses:* Automatic static-size-adaptive stack ceiling without a fixed `STACK` region size (e.g. `64 KB` stack + `448 KB` `.bss`/`.data`/DMA in `512 KB` `AXISRAM`).
- **Adopter seam:** Large buffers (`> 4 KB`) MUST stay in `StaticCell` (`AXISRAM`), never on the call stack; exceeding stack budget now deterministically triggers `HardFault` + safe-actuator reset instead of silent `.bss` corruption.

## Risks / Trade-offs

- **[Unmeasured hardware reset latency]** Register-level pin cut + `IWDG1` timing are `compile-checked` on host and `modelled` against ST `RM0433` (`LSI` `32 kHz` `±10%`), not yet `measured` on an `ARK FPV` bench oscilloscope -> Keep the pin-safe sequence free of loops/locks before any `defmt` or `SCB::sys_reset()` call.
- **[`D-Cache` DMA hazard]** Enabling `SCB::enable_dcache()` without `MPU` non-cacheable attributes would corrupt `SPI1`/`UART7`/`USART6` `AXISRAM` DMA buffers -> Enable **only** `SCB::enable_icache()` and document why `D-Cache` stays off.
- **[`overflow-checks = false` in `bbpilot`]** Prevents wrapped debug arithmetic from panicking mid-flight, relying on `bbcore`'s saturating/clamped `f32`/`u32` casts (`crates/bbcore/src/actuator.rs:64-129`) -> Keep host `cargo test --workspace` running with default overflow checks enabled.

## Migration Plan

1. Update `bbcore::{actuator,mixer}` (`all_zero_safe` + `50 Hz` surface `period_us`) with host unit + mutation tests.
2. Replace `panic-probe` in `firmware/bbpilot` with safe-pins `#[panic_handler]` + `HardFault`, `RCC.RSR` reset-reason decode, `SCB::enable_icache()`, `IWDG1`, and post-param domain timer config across `bsp-ark-h7` and `bsp-lucid-h7`.
3. Land Cargo profiles, `DEFMT_LOG`, stack-overflow guard (`OPEN-Q-4`), `Taskfile.yml` ELF link gates, and `docs/BOOTSTRAP.md` alignment.

## Open Questions

- **`OPEN-Q-1` (Needs Owner Ruling):** Panic handler logging after pins are forced safe — Option A (non-blocking re-entrancy-guarded `defmt::error!` in `#[panic_handler]`, silent `HardFault`, then `SCB::sys_reset()`) vs Option B (zero RTT writes in both handlers before `SCB::sys_reset()`)?
- **`OPEN-Q-2` (Needs Owner Ruling):** `IWDG1` arming point — Option A (`25 ms` unleashed right before the `1 kHz` loop + `DBG_IWDG1` debug-halt freeze) vs Option B (two-stage `2.0 s` boot window -> `25 ms` loop window)?
- **`OPEN-Q-3` (Needs Owner Ruling):** Post-param disarmed actuator state — Option A (`0 V` pre-param, then `400 Hz` `900 us` Quad idle / `50 Hz` `1_500 us` Rover-Boat neutral once `ParamBlock` loads) vs Option B (`0 V` zero pulses whenever disarmed, starting PWM only on arm)?
- **`OPEN-Q-4` (Needs Owner Ruling):** Stack-overflow trapping — Option B (zero-tool linker `STACK` region + Cortex-M7 `MPU` guard with stock `rust-lld`) vs Option A (`flip-link` in `.cargo/config.toml` + `.github/workflows/ci.yml` install)?
