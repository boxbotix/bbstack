// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::path::PathBuf;

/// Linker memory map for `STM32H743` (`2 MB` dual-bank internal Flash + `512 KB` AXI SRAM):
/// - `FLASH` (`0x0800_0000..0x0810_0000`, `1024 KB`): Strictly isolated to Bank 1 (`Sectors 0..7`)
///   so any Bank 2 (`0x0810_0000..0x0820_0000`, `FLASH_CR2`) parameter write or sector erase never
///   stalls Cortex-M7 AXI instruction fetches, `.rodata` literal loads, or ISR vector dispatch.
/// - `PARAM` (`0x081C_0000..0x0820_0000`, `256 KB`): Reserved exclusively for `Bank2ParamStorage`
///   A/B erase sectors (Bank 2 Sectors 6 & 7, `2 x 128 KB`). Bank 2 Sectors 0..5 (`0x0810_0000..0x081C_0000`,
///   `768 KB`) remain unallocated (`OPEN-Q-1` Option A, reserved for future signed A/B OTA staging).
/// - `STACK` (`0x2400_0000..0x2401_8000`, `96 KB` at bottom of D1 `AXISRAM`): Call stack grows
///   downward from `_stack_start = 0x2401_8000` toward `_stack_end = 0x2400_8000` (`64 KB` usable
///   stack), away from `.data`/`.bss`. The bottom `32 KB` (`0x2400_0000..0x2400_8000`) is armed as
///   a Cortex-M7 `MPU` Region 0 `No Access` guard in Thread/ISR mode (`HFNMIENA = 0`), escalating
///   stack overflows immediately into `HardFault` while keeping `32 KB` of mapped physical SRAM
///   below `_stack_end` so multi-kilobyte `sub sp` prologues + hardware exception stacking never
///   underflow `< 0x2400_0000` into `Lockup`, before `HardFault` pivots `MSP` onto `BBPILOT_FAULT_STACK`.
/// - `RAM` (`0x2401_8000..0x2408_0000`, `416 KB` D1 `AXISRAM`): `.data`, `.bss` (including
///   `BBPILOT_FAULT_STACK`), `.uninit`, and `DMA1`/`DMA2` buffers (`SPI1`, `UART7`, `USART6`),
///   isolated strictly above `_stack_start`.
const MEMORY_X: &str = "\
MEMORY
{
    FLASH : ORIGIN = 0x08000000, LENGTH = 1024K
    PARAM : ORIGIN = 0x081C0000, LENGTH =  256K
    STACK : ORIGIN = 0x24000000, LENGTH =   96K
    RAM   : ORIGIN = 0x24018000, LENGTH =  416K
}

_stack_start = ORIGIN(STACK) + LENGTH(STACK);
_stack_end   = ORIGIN(STACK) + 32K;
";

/// Post-`link.x` assertions guaranteeing strict Bank 1 (`0x0800_0000..0x0810_0000`) code/literal/LMA
/// isolation from Bank 2 (`0x0810_0000..0x0820_0000`) AND bottom-of-RAM stack placement below `.data`/`.bss`.
const FLASH_GUARD_X: &str = "\
ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) <= 0x08100000, \"ERROR(bbpilot): FLASH region crosses into Bank 2 (0x08100000..0x08200000)\");
ASSERT(ADDR(.text) + SIZEOF(.text) <= 0x08100000, \"ERROR(bbpilot): .text crosses into Bank 2 (0x08100000..0x08200000)\");
ASSERT(ADDR(.rodata) + SIZEOF(.rodata) <= 0x08100000, \"ERROR(bbpilot): .rodata crosses into Bank 2 (0x08100000..0x08200000)\");
ASSERT(__sidata + (__edata - __sdata) <= 0x08100000, \"ERROR(bbpilot): .data LMA crosses into Bank 2 (0x08100000..0x08200000)\");
ASSERT(_stack_start == ORIGIN(RAM), \"ERROR(bbpilot): _stack_start must sit immediately below RAM (.data/.bss)\");
ASSERT(_stack_end == ORIGIN(STACK) + 32768, \"ERROR(bbpilot): _stack_end must reserve 32 KB MPU guard cushion at bottom of STACK\");
ASSERT(__sdata >= _stack_start && __sbss >= _stack_start, \"ERROR(bbpilot): .data/.bss placed below _stack_start\");
";

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CARGO_ENCODED_RUSTFLAGS");
    println!("cargo:rustc-check-cfg=cfg(bbpilot_link_overflow_probe)");

    let out_dir = PathBuf::from(std::env::var_os("OUT_DIR").expect("OUT_DIR set by Cargo"));
    std::fs::write(out_dir.join("memory.x"), MEMORY_X.as_bytes()).expect("write memory.x");
    std::fs::write(out_dir.join("flash-guard.x"), FLASH_GUARD_X.as_bytes())
        .expect("write flash-guard.x");
    println!("cargo:rustc-link-search={}", out_dir.display());

    let encoded = std::env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();
    let has_link_x = encoded.split('\x1f').any(|flag| flag.contains("-Tlink.x"));
    let has_defmt_x = encoded.split('\x1f').any(|flag| flag.contains("-Tdefmt.x"));

    println!("cargo:rustc-link-arg-bins=--nmagic");
    if !has_link_x {
        println!("cargo:rustc-link-arg-bins=-Tlink.x");
    }
    println!("cargo:rustc-link-arg-bins=-Tflash-guard.x");
    if !has_defmt_x {
        println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    }
}
