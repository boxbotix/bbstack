## ADDED Requirements

### Requirement: Strict `1024 KB` Bank 1 firmware `FLASH` isolation and disarmed-only Bank 2 parameter saves
`firmware/bbpilot` SHALL constrain `FLASH` (`text`, `rodata`, and `.data` load regions) strictly to `STM32H743` Bank 1 (`0x0800_0000..0x0810_0000`, `1024 KB`) so code never spills into Bank 2 (`0x0810_0000..0x0820_0000`), reject any parameter save attempt with `ParamStoreError::BusyArmed` unless both hardware `nARMED` and the arm-preload latch are disarmed, and execute Bank 2 sector erases without stalling armed loops or starving `IWDG1`.

#### Scenario: Linker rejects Bank 2 spillover and `save_params_if_changed` refuses armed calls
- **WHEN** `firmware/bbpilot` is linked with `bbpilot_link_overflow_probe` exceeding `1024 KB`, or `save_params_if_changed` is invoked while armed or arm-staging
- **THEN** linking fails at the `0x0810_0000` Bank 1 boundary (`tools/check_firmware_elf.sh` confirms all Flash load segments sit `< 0x0810_0000`), and armed/staging `save_params_if_changed` returns `Err(ParamStoreError::BusyArmed)` with zero Flash writes or erases
