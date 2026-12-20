## ADDED Requirements

### Requirement: Provisioned `UART7` trunk baud selection from `ParamBlock` on `ARK FPV`
`firmware/bbpilot` SHALL pass `boot_params.active_params.trunk_baud.as_bps()` (`921_600` bps default or `3_000_000` bps legged profile, validated within `921_600..=3_000_000`) to `board.spawn_companion_trunk` and report the effective baud rate in its boot banner, keeping `PE6` (`nARMED`) disarmed and preserving `bsp-lucid-h7` compile parity.

#### Scenario: Both `bsp-ark-h7` and `bsp-lucid-h7` link cleanly with `ParamBlock`-driven `UART7` trunk baud selection
- **WHEN** `task check:firmware` builds dev and release ELFs for `bsp-ark-h7` and `bsp-lucid-h7` on `thumbv7em-none-eabihf`
- **THEN** `firmware/bbpilot/src/main.rs` passes `boot_params.active_params.trunk_baud.as_bps()` into `spawn_companion_trunk` and the boot banner, both targets compile and link cleanly within Bank 1 (`< 0x0810_0000`) with zero warnings, and `PE6` (`nARMED`) + all 9 PWM pins remain locked disarmed
