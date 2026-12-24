## REMOVED Requirements

### Requirement: `ARK FPV` `USART1` `2 Mbps` `DxlUartBus` break-before-make DMA driver (`bsp-ark-h7`)
**Reason**: Gate-1 `PhoneBot` is moving its 13-DoF `XL430-W250-T` DYNAMIXEL servo bus off `ARK FPV` `USART1` (`PB6`–`PB9` + external `SN74LV125AN`) onto a companion `U2D2` USB adapter (`#215` / `#216`), freeing `ARK FPV`'s `GPS` header (`USART1`/`I2C1`) across all domains.
**Migration**: `DxlUartBus`, `ArkUsart1DxlPins`, `ArkDxlJointBusHandle`, `spawn_dxl_joint_bus`, and `bbdxl` are removed from `firmware/bbpilot`; `crates/bbdxl`, `crates/bbcore::legged`, `bbwire` joint frames, and `bbsim::VirtualReflexNode` remain intact for companion `U2D2` (`#216`), SITL, and Gate 2–4 `MoteusCanBus` (zero `// spec:` citations reference this removed heading).

## ADDED Requirements

### Requirement: `ARK FPV` power-module voltage and current telemetry sampling (`bsp-ark-h7`)
On `bsp-ark-h7`, `firmware/bbpilot` SHALL leave `GPS` (`USART1`/`I2C1`, `PB6`–`PB9`) unconfigured across all domains and SHALL sample the `ARK FPV` power-module voltage and current sense inputs (`PB0` `ADC1_INP9` `21.0x` divider, `PC2` `ADC123_INP12` `CURR_IN_EXT`, and `PA9`/`PF13`/`PG1` presence signals via `#![no_std]` `bbdrv` helpers) non-blockingly into `250 Hz` `McuTelemetry.power`, keeping `PE6` disarmed and adding zero `CommandMux` failsafes.

#### Scenario: `bsp-ark-h7` frees `GPS` (`PB6`–`PB9`), samples power-module telemetry non-blockingly, and reports USB-only bench boots cleanly
- **WHEN** `task check:firmware` builds and verifies dev and release `bsp-ark-h7` ELFs on `thumbv7em-none-eabihf` and `crates/bbdrv` host unit tests evaluate USB-only (`< 5_600 mV` / absent battery rail), exact `5_600 mV` boundary, 3S–12S battery voltages (`11_100 mV`–`54_000 mV`), uncalibrated vs calibrated current inputs, and saturation limits against independent hand-derived literal oracles
- **THEN** `firmware/bbpilot` links cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, zero `DxlUartBus`/`USART1` symbols, `PB6`–`PB9` untouched across all domains, and `PE6` (`nARMED`) locked disarmed
- **AND** `bbdrv` returns `PowerTelemetry::Unavailable` for USB-only or open-circuit inputs, calibrated `PowerTelemetry::Sample { voltage_mv, current_ma }` matching literal oracles for valid battery inputs, and zero `CommandMux` arm-inhibit or failsafe transitions on any domain
