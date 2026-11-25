# Proposal: `bbpilot-fault-watchdog-36` — Safe Actuator State on Panic/HardFault/Hang, `IWDG1` & Pre-Param Output Hardening

Track: `design` (alters MCU fault/panic/watchdog reset paths, boot-time actuator PWM state across vehicle domains, and firmware build/linker gates on the safety path)
Addresses: #36 (Parent epic: #30 — Pre-bench safety, wire-contract & firmware fault-path hardening)
Author: `gemini` (`gemini-4-carbon`, `low`)
Approved-by: coby (2026-11-25) sha256:3586181195de

## Why

`firmware/bbpilot/src/main.rs:15` links `panic-probe` (`firmware/bbpilot/Cargo.toml:21`), which masks interrupts and traps into `cortex-m-rt`'s infinite `HardFault` loop while `TIM5`, `TIM8`, and `TIM4` (`firmware/bbpilot/src/bsp/ark_h7.rs:235-301`) continue driving their last `CCRx` PWM waveform in hardware and `PE6` (`nARMED`, `ark_h7.rs:154-180`) keeps its last state. No independent watchdog (`IWDG1`) is configured anywhere (`main.rs:58-202`), so a panic, `HardFault`, or hung executor task leaves actuators energized until battery disconnect. In addition, `ark_h7.rs:1634-1653` initializes all 9 outputs as `400 Hz` / `900 us` unipolar motors (`crates/bbcore/src/actuator.rs:195-200`) **before** `Bank2ParamStorage::init_bank2` loads `ParamBlock.vehicle_domain`, slamming a Rover or Boat servo to an end-stop and over-driving `50 Hz` servos at boot; `Cargo.toml:1-32` defines no `[profile]`; `.cargo/config.toml:1-6` and `firmware/bbpilot/.cargo/config.toml:1-11` omit stack-overflow protection (`docs/BOOTSTRAP.md:8`) and default `DEFMT_LOG`; and `SCB::enable_icache()` is never called (`ark_h7.rs:1624-1630`, `lucid_h7.rs:157-162`).

## What Changes

- Replace `panic-probe` with safe-pins-first `#[panic_handler]` and `#[exception] unsafe fn HardFault` handlers (`OPEN-Q-1`) that immediately release `PE6` (`nARMED`) high-Z, disable `TIM5`/`TIM8`/`TIM4` outputs, force all 9 `ARK FPV` actuator GPIOs push-pull LOW (`0 V`) via `pac` registers, and issue `SCB::sys_reset()`, logging `RCC.RSR` reset causes on the subsequent boot.
- Configure `STM32H7` `IWDG1` fed **exclusively** once per completed `1 kHz` `CommandMux` control-loop tick (`OPEN-Q-2`), so any hung async task, ISR storm, or infinite loop resets the MCU back into its disarmed boot state within milliseconds.
- Replace pre-param `400 Hz` / `900 us` boot PWM (`ark_h7.rs:1634-1648`) with universal `ZeroOutput` (`0 us` / constant `0 V` LOW) across all 9 pins before `ParamBlock` loads, and apply domain-safe PWM rate and disarmed behavior (`400 Hz` Quad vs `50 Hz` Rover/Boat, `OPEN-Q-3`).
- Add explicit `[profile.dev]` / `[profile.release]` settings in `firmware/bbpilot/Cargo.toml`, default `DEFMT_LOG = "info"` (`force = false`), Cortex-M7 `I-Cache` enable (`D-Cache` kept off for `AXISRAM` DMA coherency), and deterministic stack-overflow fault protection (`flip-link` vs linker+MPU stack guard, `OPEN-Q-4`).

## Decisions you are making by approving

- **Firmware hits a software panic or CPU fault while motors or servos are active (`OPEN-Q-1`):** Instead of freezing with timers still pulsing the last throttle or steering command until the battery is unplugged, the flight controller immediately releases the external arm-enable line to its safe state and pulls all nine motor and servo signal wires to zero volts (motors cut power and servos go limp) before resetting the processor (`OPEN-Q-1` chooses whether a software panic writes a brief non-blocking debug log after cutting outputs or resets immediately with zero log writes).
- **The 1 kHz flight-control loop stalls or starves while hardware timers or background tasks keep running (`OPEN-Q-2`):** Because the hardware watchdog is only fed after each completed flight-control step, a hung control loop resets the processor within milliseconds (`25 ms` proposed), immediately cutting the external arm-enable line and pulling all nine motor and servo signal wires to zero volts (`OPEN-Q-2` chooses whether the watchdog arms right after startup Flash/sensor setup or in two stages across boot and runtime, with debugger-halt freeze in debug builds).
- **Power-on or processor reset on a quadcopter, rover, or boat before and after saved Flash settings load (`OPEN-Q-3`):** While booting before vehicle type settings load from Flash, all nine motor and servo wires stay flat at zero volts with no pulses — preventing rover or boat steering servos from slamming to an end-stop or overheating on fast quadcopter pulse rates, and keeping motors silent. After vehicle settings load, `OPEN-Q-3` chooses whether disarmed outputs emit domain-matched idle/neutral pulses (`400 Hz` motor-idle pulses on quadcopters; `50 Hz` centered neutral pulses on rovers and boats so hobby speed controllers finish startup) or stay flat at zero volts until armed.
- **Call stack overflows RAM in firmware (`OPEN-Q-4`):** Instead of silently overwriting flight-control state and sensor buffers in memory, a stack overflow immediately triggers the CPU fault handler, cutting all motor and servo wires to zero volts and resetting the processor (`OPEN-Q-4` chooses an external `flip-link` linker wrapper in Cargo/CI vs a built-in bottom-of-RAM linker layout + hardware memory-protection guard).

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `firmware-bsp`: Require safe-pins-first `panic`/`HardFault` reset handlers, control-loop-only `IWDG1` supervision, `RCC.RSR` reset-cause reporting, pre-param `0 V` (`ZeroOutput`) boot initialization, domain-configured post-param PWM (`400 Hz` Quad / `50 Hz` surface), `SCB` `I-Cache` enable, explicit Cargo profiles, default `DEFMT_LOG`, and stack-overflow trapping.
- `actuator-pwm`: Add `ActuatorConfig::all_zero_safe()` and per-domain PWM period (`2_500 us` `400 Hz` Quad vs `20_000 us` `50 Hz` surface) in `domain_actuator_config`.

## Impact

- `crates/bbcore/src/{actuator.rs,mixer.rs}`, `firmware/bbpilot/{Cargo.toml,build.rs,.cargo/config.toml}`, `firmware/bbpilot/src/{main.rs,bsp/mod.rs,bsp/ark_h7.rs,bsp/lucid_h7.rs}`, `.cargo/config.toml`, `Taskfile.yml`, `docs/BOOTSTRAP.md`, and (under `OPEN-Q-4` Option A) `.github/workflows/ci.yml`.
