## REMOVED Requirements

### Requirement: `ARK FPV` `USART1` `2 Mbps` `DxlUartBus` break-before-make DMA driver (`bsp-ark-h7`)
**Reason**: Gate-1 `PhoneBot` is moving its 13-DoF `XL430-W250-T` DYNAMIXEL servo bus off `ARK FPV` `USART1` (`PB6`–`PB9` + external `SN74LV125AN`) onto a companion `U2D2` USB adapter (`#215` / `#216`), freeing `ARK FPV`'s `GPS` header (`USART1`/`I2C1`) across all domains.
**Migration**: `DxlUartBus`, `ArkUsart1DxlPins`, `ArkDxlJointBusHandle`, `spawn_dxl_joint_bus`, emergency `PB8`/`PB9` writes, and `bbdxl` are removed from `firmware/bbpilot`; `crates/bbdxl`, `crates/bbcore::legged`, Wire v7 `bbwire` joint frames, and `bbsim::VirtualReflexNode` remain intact for companion `U2D2` (`#216`), SITL, and Gate 2–4 `MoteusCanBus` (zero `// spec:` citations reference this removed heading).

## ADDED Requirements

### Requirement: `ARK FPV` `GPS` header (`USART1`/`I2C1`, `PB6`–`PB9`) free across all domains (`bsp-ark-h7`)
On `bsp-ark-h7`, `firmware/bbpilot` SHALL omit `DxlUartBus`, `USART1`/`DMA1_CH6`/`DMA1_CH7` bindings, emergency `PB8`/`PB9` pin writes, and the `bbdxl` crate dependency, leaving `GPS` (`USART1`/`I2C1`, `PB6`–`PB9`) unconfigured across all domains and keeping `Biped` fail-closed disarmed (`PE6` high-Z, all 9 PWM pins `0 V` LOW) until companion `U2D2` ownership lands in `#216`.

#### Scenario: `bsp-ark-h7` links cleanly with `GPS` (`PB6`–`PB9`) untouched and `Biped` disarmed fail-closed
- **WHEN** `task check:firmware` builds and verifies dev and release `bsp-ark-h7` ELFs on `thumbv7em-none-eabihf` and `task check:nostd` + `cargo test -p bbdxl -p bbcore -p bbsim` run
- **THEN** `firmware/bbpilot` compiles and links cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, no `DxlUartBus` symbols and no dedicated `USART1`/`DMA1_STREAM6`/`DMA1_STREAM7` handler or driver (preserving only vector-table `DefaultHandler` aliases), `PB6`–`PB9` untouched across all domains, and `PE6` (`nARMED`) locked disarmed
- **AND** `crates/bbdxl`, `crates/bbcore::legged`, Wire v7 `bbwire` joint frames, and `bbsim::VirtualReflexNode` continue passing without modification
