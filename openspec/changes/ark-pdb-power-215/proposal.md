# Proposal: Retire ARK FPV USART1 DxlUartBus and add ARK FPV power-module telemetry

Track: `design` (safety-path changes in `firmware/bbpilot/src/**`, `crates/bbwire/src/**`, and `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md`, plus four capability specs)
Addresses: #215
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the flight controller boots on a biped or any other vehicle after retiring its onboard serial servo bus:** the flight controller leaves its GPS connector pins completely untouched and unconfigured across all vehicle types, keeps its hardware arming interlock released and all pulse-width outputs forced to zero volts on bipeds, and keeps biped arming locked disarmed on the flight controller until the companion computer owns the USB servo bus and posture supervisor in the follow-up change, while quadcopters, rovers, boats, and quadrupeds keep their existing physical behavior.
- **When the flight controller monitors its connected power module on a battery-powered rig versus a USB-only bench boot:** the flight controller samples its onboard analog battery voltage and external current sense inputs rather than claiming the freed GPS connector bus for a digital power monitor, reports calibrated battery voltage and current when battery power is present (leaving current unset when no external current scale is configured or wired), and explicitly marks power telemetry unavailable on USB-only bench boots without fabricating zero readings or changing motor behavior.
- **When board power telemetry travels over the companion serial link:** the board-to-board wire protocol advances its version so mismatched peers fail fast before decoding, carries explicit unavailable versus calibrated battery voltage and optional current readings with full high-voltage and high-current range, and remains strictly observational so low or absent board voltage never triggers an automatic disarm or failsafe on any vehicle.
- **When the companion computer or host simulator processes flight-controller telemetry:** the companion health summary, command-line status output, and flight-recorder streams expose board power availability, battery voltage, and battery current alongside existing telemetry while keeping live streaming read-only and leaving ground-control system-status battery fields untouched for now, and the host simulator emits deterministic simulated power readings matching each vehicle type.

## Why

Gate-1 PhoneBot is moving its thirteen-servo serial bus off the flight controller's GPS header onto a USB adapter connected to the companion computer (`#216`), freeing the flight controller's GPS connector across every vehicle domain. Meanwhile, board-level battery voltage and current telemetry from the flight controller's power-module inputs must reach the companion trunk, flight recorder, and host simulator alongside per-servo rail readings, while reporting USB-only bench boots cleanly. Because outputs stay locked disarmed in firmware and no physical power-module bench measurement runs in this session, all verification evidence is `modelled` or `compile-checked` (never hardware-`measured`).

## What Changes

- `firmware/bbpilot`: remove `DxlUartBus`, `ArkUsart1DxlPins`, `ArkDxlJointBusHandle`, the `PB6`–`PB9` `SN74LV125AN` DMA driver, `Biped` `USART1` spawn, and `bbdxl` dependency while keeping `crates/bbdxl`, `crates/bbcore::legged`, `bbwire` joint frames, and `bbsim` intact; add non-blocking `ARK FPV` power-module voltage/current sampling (`bsp-ark-h7`) backed by host-testable `#![no_std]` calibration/presence helpers in `crates/bbdrv` with `PROVENANCE.md` / `THIRD_PARTY_NOTICES` attribution.
- `crates/bbwire`, `crates/bbnav`, & `crates/bbsim`: advance to Wire v8 adding `PowerTelemetry` to `McuTelemetry`, surface availability/voltage/current in `bbnav::trunk::TrunkHealthSnapshot`, `bbnav trunk` CLI output, and `bbnav::mcap_log` (`/mcu/telemetry` + `/trunk/health`), and mirror deterministic simulated readings in `bbsim::VirtualReflexNode`.
- `openspec/specs/`: remove retired `DxlUartBus` requirement from `firmware-bsp`, add `ARK FPV` power-module sampling, decouple `crsf-mux` stationary gating from retired `ARK FPV` `DxlUartBus`, and add Wire v8 + `.mcap` power-telemetry requirements.

## Capabilities

- Modified capabilities: `firmware-bsp`, `crsf-mux`, `wire-link`, `telemetry-mcap`.

## Impact

- Modified crates & files: `firmware/bbpilot`, `crates/bbdrv`, `crates/bbwire`, `crates/bbnav`, `crates/bbsim`, `THIRD_PARTY_NOTICES`, `openspec/specs/`.
- Planned gate files touched by `tasks.md`: `none`.
