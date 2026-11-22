# firmware-bsp Specification

## Purpose
Defines the supported STM32H7 board-support feature set (`bsp-ark-h7` default, `bsp-lucid-h7` alternate), verification gate coverage (`Taskfile.yml`), and hardware bootstrap pin/connector contracts (`docs/BOOTSTRAP.md`) for `firmware/bbpilot`.
## Requirements
### Requirement: Single-board STM32H7 feature selection and dual-BSP verification gate
The `firmware/bbpilot` crate SHALL default to `bsp-ark-h7` (`embassy-stm32/stm32h743ii`), provide `bsp-lucid-h7` (`embassy-stm32/stm32h743vi`) as an explicit `--no-default-features` target without legacy `STM32F427` features, reject builds with zero or multiple board features enabled, and pass `task check:firmware` across both `bsp-ark-h7` and `bsp-lucid-h7` on `thumbv7em-none-eabihf`.

#### Scenario: Default ARK FPV H7 and alternate Lucid H7 targets pass firmware verification
- **WHEN** `task check:firmware` (or `task verify`) runs on the repository
- **THEN** `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` and `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --no-default-features --features bsp-lucid-h7` both exit `0`

#### Scenario: Missing or simultaneous board features fail compilation
- **WHEN** `firmware/bbpilot` is checked with `--no-default-features` alone or `--all-features`
- **THEN** compilation fails deterministically rather than silently selecting an ambiguous MCU pinout

### Requirement: Verified ARK FPV connector map and Just A Pi crossover trunk specification
`docs/BOOTSTRAP.md` SHALL document the verified `ARK FPV` (`STM32H743IIK6`) peripheral and connector assignments — distinguishing the **8-pin JST-GH `PWM UART4`** connector (Pins 4–7 `TIM5` Ch 1–4, Pin 1 `VBAT IN`, Pin 2 `CURR_IN_EXT`, Pin 3 `UART4_RX_EXT`, Pin 8 `GND`) from the **6-pin JST-SH `PWM EXTRA`** connector (Pins 1–4 `TIM8` Ch 5–8, Pin 5 `TIM4` Ch 9, Pin 6 `GND`) — alongside the 5-wire `TELEM` (`UART7`) <-> `ARK Just A Pi` `UART3` (`/dev/ttyAMA3`) null-modem crossover (`2<->3`, `4<->5`, `6->6` `GND`) with Pin 1 (`5V`) unpopulated.

#### Scenario: Actuator and companion trunk pinouts match vendor hardware tables
- **WHEN** an implementer or bench builder consults `docs/BOOTSTRAP.md` for `ARK FPV` and `ARK Just A Pi`
- **THEN** channels 1–4 map to 8-pin JST-GH `PWM UART4`, channels 5–9 map to 6-pin JST-SH `PWM EXTRA`, and the `TELEM` <-> `UART3` trunk crosses `TX`/`RX` and `CTS`/`RTS` without connecting the `5V` pins

