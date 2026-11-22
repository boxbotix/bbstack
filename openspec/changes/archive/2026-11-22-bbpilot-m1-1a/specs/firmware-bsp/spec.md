## ADDED Requirements

### Requirement: Bootable Cortex-M7 480 MHz runtime and explicit `TIM15` time driver
`firmware/bbpilot` SHALL target `cortex-m7` (`thumbv7em-none-eabihf`) with `-Tlink.x` and `-Tdefmt.x` linker scripts, link `embassy-executor`, `defmt`, `defmt-rtt`, and `panic-probe` into a complete ELF exposing vector-table entry symbols (`_start` / `Reset`) with zero linker warnings, reserve `TIM15` (`time-driver-tim15`) for `embassy-time` so `TIM2`, `TIM4`, `TIM5`, and `TIM8` remain uncontested, and configure the `16 MHz` HSE oscillator into a `480 MHz` `SYSCLK` / `240 MHz` `HCLK` / `120 MHz` `APB1..APB4` (`240 MHz` timer kernel clock) tree under `VoltageScale::Scale0`.

#### Scenario: Full ELF build links vector table cleanly on ARK FPV H7 and Lucid H7
- **WHEN** `cargo build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` (and `--no-default-features --features bsp-lucid-h7`) runs
- **THEN** Cargo links a complete ELF binary containing `Reset` / `_start` vector symbols with zero compiler or linker warnings

### Requirement: ARK FPV `PE6` (`nARMED`) high-Z disarm interlock and 9-channel disarmed PWM boot initialization
On `bsp-ark-h7`, `firmware/bbpilot/src/bsp/ark_h7.rs` SHALL initialize active-low RGB status LEDs (`PE3` Red, `PE4` Green, `PE5` Blue), configure `PE6` (`nARMED`) as a high-impedance floating input (`Pull::None`, pulled high externally = SAFE/DISARMED) that only drives LOW when explicitly armed, and initialize all 9 hardware timer PWM outputs — Ch 1–4 on `TIM5` (`PI0`=`TIM5_CH4`, `PH12`=`TIM5_CH3`, `PH11`=`TIM5_CH2`, `PH10`=`TIM5_CH1` on 8-pin JST-GH `PWM UART4` Pins 4–7), Ch 5–8 on `TIM8` (`PI5`=`TIM8_CH1`, `PI6`=`TIM8_CH2`, `PI7`=`TIM8_CH3`, `PI2`=`TIM8_CH4` on 6-pin JST-SH `PWM EXTRA` Pins 1–4), and Ch 9 on `TIM4` (`PD12`=`TIM4_CH1` on `PWM EXTRA` Pin 5) — with disarmed compare duty loaded via `bbcore::actuator` BEFORE enabling any timer channel output.

#### Scenario: Boot initialization locks `nARMED` high-Z and loads disarmed PWM duty across all 9 channels
- **WHEN** `bsp::init()` completes at MCU boot on `bsp-ark-h7`
- **THEN** `PE6` (`nARMED`) remains in high-Z input mode (disarmed), channels 1–4 map to `PI0`/`PH12`/`PH11`/`PH10` (`TIM5_CH4..CH1`), channels 5–8 map to `PI5`/`PI6`/`PI7`/`PI2` (`TIM8_CH1..CH4`), channel 9 maps to `PD12` (`TIM4_CH1`), and every PWM channel has its disarmed compare ticks applied prior to enabling output
