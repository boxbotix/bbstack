# Design: `ark-h7-pivot`

Architect: `gemini` (`gemini-4-carbon`, `medium`)

## Context

- `firmware/bbpilot/Cargo.toml:13-17` on `main` (`5f6210b`) set `default = ["bsp-pixracer-f4"]` (`embassy-stm32/stm32f427vi`) alongside `bsp-ark-h7` (`embassy-stm32/stm32h743ii`) and `bsp-lucid-h7` (`embassy-stm32/stm32h743vi`); `git log -S 'bsp-pixracer-f4'` confirms it was introduced at bootstrap (`e8d3f55`) and never backed by a `pixracer_f4.rs` implementation.
- `firmware/bbpilot/src/bsp/mod.rs:1-8` on `main` defined `BOARD_NAME` constants behind `#[cfg(feature = "...")]` without checking mutual exclusion or missing feature selection.
- `Taskfile.yml:35-40` (`check:firmware`), `AGENTS.md:10,18`, and `.agents/rules/fmu-embassy.md:10` verified `--features bsp-pixracer-f4` and `--no-default-features --features bsp-ark-h7`, leaving `bsp-lucid-h7` unchecked by `task verify`.
- `docs/BOOTSTRAP.md:11-34`, `docs/ARCHITECTURE.md:29,51,59-80`, and `docs/ROADMAP.md:3,16-36` on `main` documented Pixracer R12/R15 (`STM32F427VIT6`) + Raspberry Pi 4 as the Phase 1–2 bench rig prior to a Phase 3 H7 swap.
- Official ARK FPV & ARK Just A Pi hardware references and Tier-1 BSD-3 `PX4/PX4-Autopilot` (`boards/ark/fpv/`) map Ch 1–4 (`TIM5` `PI0`/`PH12`/`PH11`/`PH10`) + `VBAT IN` + `CURR_IN_EXT` + `UART4_RX_EXT` to **8-pin JST-GH `PWM UART4`**, Ch 5–9 (`TIM8` `PI5`/`PI6`/`PI7`/`PI2` + `TIM4` `PD12`) + `GND` to **6-pin JST-SH `PWM EXTRA`**, and host DTE `TX`/`RX`/`CTS`/`RTS` on both `ARK FPV` `TELEM` (`UART7`) and `Just A Pi` `UART3` (`GPIO8`–`GPIO11`).

## Goals / Non-Goals

**Goals:**
- Standardize `firmware/bbpilot` default builds and `task verify` gates on obtainable NDAA STM32H743 hardware (`bsp-ark-h7` default, `bsp-lucid-h7` alternate) before Slice 1 (`#4`) begins.
- Pin exact `ARK FPV` (`STM32H743IIK6`) connector/pin definitions (`PWM UART4` 8-pin JST-GH vs `PWM EXTRA` 6-pin JST-SH) and `ARK Just A Pi` (`CM5`) 5-wire null-modem + Pin 1 `5V`-isolated trunk rules in `docs/BOOTSTRAP.md`.

**Non-Goals:**
- Runtime `embassy-stm32` clock/timer/UART/SPI drivers in `firmware/bbpilot/src/bsp/ark_h7.rs` (scoped to vertical slices `#4`, `#5`, `#7`, `#8`).
- Host crate logic (`bbcore`, `bbwire`, `bbcrsf`, `bbnav`, `bblink`, `bbsim`).

## Decisions

### Decision 1: Retire `bsp-pixracer-f4` vs Retain as Optional Feature (`firmware/bbpilot` & `Taskfile.yml`)
- **Option A (Chosen by Owner): Remove `bsp-pixracer-f4`, set `default = ["bsp-ark-h7"]`, and verify both `bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7` in `Taskfile.yml`.**
  - *Cost:* Drops `stm32f427vi` compile coverage.
  - *Blast radius:* `firmware/bbpilot/{Cargo.toml,src/bsp/mod.rs}`, `Taskfile.yml`, `AGENTS.md`, `.agents/rules/fmu-embassy.md`, `docs/*`, and Issues `#3`–`#9`.
  - *Forecloses:* Flashing `bbpilot` onto legacy `STM32F427` hardware without re-adding an F4 feature.
  - *Adopter seam:* `cargo check/build --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf` targets `ARK FPV` (`stm32h743ii`) out of the box; selecting `bsp-lucid-h7` requires `--no-default-features --features bsp-lucid-h7` (otherwise `stm32-metapac`'s build script — and `bsp/mod.rs`'s `compile_error!` guard — rejects dual MCU features).
- **Option B: Keep `bsp-pixracer-f4` as an optional non-default feature alongside `bsp-ark-h7` and `bsp-lucid-h7`.**
  - *Cost:* Every future `bbpilot` peripheral slice (`#4`–`#8`) must either maintain dead `STM32F427` `bxCAN`/`SPI2` FRAM stubs for hardware nobody owns or litter `main.rs` with `#[cfg]` stubs.
  - *Blast radius:* Ongoing token and maintenance drag across every Phase 1–3 firmware PR.
  - *Forecloses:* Clean STM32H7-only `FDCAN` / `BDShot` / internal-Flash assumptions in `bbpilot`.

### Decision 2: Companion Carrier & `bbwire` Trunk Topology (`ARK Just A Pi` CM5 -> `ARK Just A Jetson` Orin)
- **Option A (Chosen by Owner): `ARK Just A Pi` (`CM5 Wireless Lite`) connected to `ARK FPV` `TELEM` (`UART7`) via a 5-conductor null-modem JST-GH crossover (`2<->3`, `4<->5`, `6->6` `GND`, Pin 1 `5V` omitted).**
  - *Cost:* Requires clicking 5 pre-crimped JST-GH leads into two 6-pin housings in crossover order instead of using a 1:1 Pixhawk cable.
  - *Blast radius:* Documented in `docs/BOOTSTRAP.md` and `docs/ROADMAP.md`; `bbnav` takes `--serial-port /dev/ttyAMA3` (`dtoverlay=uart3,ctsrts`).
  - *Forecloses:* Powering `ARK FPV` from `Just A Pi`'s 500 mA `UART3` fuse or vice-versa (both boards use dedicated USB-C on bench and `ARK PAB Power` / `PWM UART4` `VBAT IN` on vehicle).
  - *Adopter seam:* Bench/field builders MUST omit Pin 1 (`5V`) and cross `TX<->RX` (`2<->3`) + `CTS<->RTS` (`4<->5`); using a straight 1:1 6-pin JST-GH cable ties `TX->TX` (silent link) and back-feeds two independent 5V regulators. Migrating later to `ARK Just A Jetson` reuses the exact same `ARK FPV`, `ARK PAB Power` 6-pin CLIK-Mate cable, `ARK Hadron Adapter` cables, and crossover UART cable (`/dev/ttyTHS*`).
- **Option B: Integrated `ARK Pi6X` carrier/flight-controller combo.**
  - *Cost:* Single-board convenience, but `ARK Pi6X`'s shared internal USB hub is limited to Full-Speed USB 1.1 (`12 Mbps`), incompatible with `ARK Hadron Adapter`'s High-Speed USB 2.0 Boson 640R thermal UVC stream, and CM5 disables `CAM0`.
  - *Blast radius:* Requires replacing both flight controller and carrier board to add Hadron 640R or Orin compute.
  - *Forecloses:* Zero-throwaway Hadron 640R EO/IR integration.

## Risks / Trade-offs

- **[Risk] Harness miswiring between 8-pin JST-GH `PWM UART4` and 6-pin JST-SH `PWM EXTRA`** -> Mitigation: `docs/BOOTSTRAP.md` explicitly names connector families and pin numbers (`PWM UART4` 8-pin JST-GH Pins 4–7 = Ch 1–4, Pin 3 = `UART4_RX_EXT` ESC telemetry; `PWM EXTRA` 6-pin JST-SH Pins 1–5 = Ch 5–9, Pin 6 = `GND`).
- **[Risk] `ARK-FPV` (`IIM-42653`) vs `ARK-FPV-32X` (`LSM6DSV32X`) stock rotation** -> Mitigation: Both share identical `SPI1` pins (`PA5`/`PG9`/`PB5`, `PI9` `CS`, `PF2` `DRDY`, `PI11` power enable); `docs/BOOTSTRAP.md` and Issue `#5` specify runtime `WHO_AM_I` (`0x56` vs `0x70`) detection.

## Migration Plan

1. Obtain owner `Approved-by:` digest on `ark-h7-pivot` (`proposal.md` + `design.md`) and clear the `tasks.md` hold.
2. Verify `firmware/bbpilot/{Cargo.toml,src/bsp/mod.rs}`, `Taskfile.yml`, `AGENTS.md`, `.agents/rules/fmu-embassy.md`, and `docs/{ARCHITECTURE,BOOTSTRAP,ROADMAP}.md` pass `task verify`.
3. Archive `openspec/changes/ark-h7-pivot` into `openspec/changes/archive/<date>-ark-h7-pivot/` + `openspec/specs/firmware-bsp/spec.md` on `gemini/ark-h7-pivot` prior to re-review and squash-merge.

## Open Questions

None — Coby selected **Decision 1 Option A** and **Decision 2 Option A**; PR #14 review revision corrects `PWM UART4` (8-pin JST-GH) / `PWM EXTRA` (6-pin JST-SH) connector tables and records this design change for owner digest sign-off.
