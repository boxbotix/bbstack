# Proposal: Retire ARK FPV USART1 DxlUartBus and add ARK 12S PAB power telemetry

Track: `design` (safety-path changes in `firmware/bbpilot/src/**` and `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md`, plus four capability specs)
Addresses: #215
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:a8703bc5b057

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the flight controller boots on a biped or any other vehicle after retiring its onboard serial servo bus:** the flight controller leaves its GPS connector pins completely untouched and unconfigured across all vehicle types, keeps its hardware arming interlock released and all pulse-width outputs forced to zero volts on bipeds, and keeps biped arming locked disarmed on the flight controller until the companion computer owns the USB servo bus and posture supervisor in the follow-up change, while quadcopters, rovers, boats, and quadrupeds keep their existing physical behavior.
- **When the companion computer monitors the fitted high-voltage power module on a battery-powered rig versus a bench setup without the module:** the companion computer reads the digital power monitor directly over its carrier power connector bus using calibrated register math rather than adding a second flight-controller analog driver or bumping the board-to-board wire protocol, reports calibrated battery voltage and signed current when the module responds, and reports power telemetry unavailable cleanly on unsupported hosts or bench rigs without the module while never changing arming, authority, failsafe, or actuator output on any vehicle.
- **When the companion computer or host simulator publishes trunk health and flight recordings:** trunk health stores one unified power telemetry value without a separate mutable availability flag that can disagree with voltage presence, derives nullable voltage and current fields for the command-line summary, flight-recorder health topic, and read-only live telemetry stream while keeping ground-control battery fields deferred, and the host simulator supplies deterministic default power readings per vehicle type while test fixtures exercise unavailable, voltage-only, and full current cases.

## Why

Gate-1 PhoneBot is moving its thirteen-servo serial bus off the flight controller's GPS header onto a USB adapter on the companion computer (`#216`), freeing the flight controller's GPS connector across every vehicle domain. Meanwhile, the owner confirmed that the fitted board-level power monitor is the ARK 12S PAB Power Module plugged into the companion carrier's power header, so sampling it directly on the companion computer avoids claiming any flight-controller GPS pins, avoids building an unbacked analog driver, and keeps the board-to-board wire protocol unchanged. Because outputs stay locked disarmed in firmware and no physical power-module bench measurement runs in this session, all verification evidence is `modelled` or `compile-checked` (never hardware-`measured`).

## What Changes

- `firmware/bbpilot`: remove `DxlUartBus`, `ArkUsart1DxlPins`, `ArkDxlJointBusHandle`, the `PB6`–`PB9` `SN74LV125AN` DMA driver, `Biped` `USART1` spawn, emergency `PB8`/`PB9` writes, and `bbdxl` dependency while keeping `crates/bbdxl`, `crates/bbcore::legged`, `bbwire` Wire v7 (including `LeggedJointTargets`/`JointTelemetry`), and `bbsim` intact.
- `crates/bbdrv`, `crates/bbnav`, & `crates/bbsim`: add pure `#![no_std]`/`#![forbid(unsafe_code)]` TI `INA238` (`0x45`, `0.1 mΩ` shunt) register/math helpers and `PowerTelemetry` in `crates/bbdrv` (with Tier-1 `PX4/PX4-Autopilot` + ARK datasheet notices in `THIRD_PARTY_NOTICES`); add a non-blocking Linux `/dev/i2c-1` reader in `crates/bbnav` (using existing `rustix`, zero new third-party crates) reporting `Unavailable` cleanly when absent; carry `PowerTelemetry` directly on `TrunkHealthSnapshot` and derive CLI, `/trunk/health` `.mcap`, and read-only Foxglove fields; add deterministic per-domain simulated `PowerTelemetry` in `bbsim` wired into SITL.
- `openspec/specs/`: remove retired `DxlUartBus` requirement and record freed `GPS` header in `firmware-bsp`, decouple `crsf-mux` stationary gating from retired `ARK FPV` `DxlUartBus`, and add `ARK 12S PAB` `INA238` trunk-health and `/trunk/health` `.mcap`/Foxglove requirements.

## Capabilities

- Modified capabilities: `firmware-bsp`, `crsf-mux`, `wire-link`, `telemetry-mcap`.

## Impact

- Modified crates & files: `firmware/bbpilot`, `crates/bbdrv`, `crates/bbnav`, `crates/bbsim`, `THIRD_PARTY_NOTICES`, `openspec/specs/`.
- Planned gate files touched by `tasks.md`: `none`.
