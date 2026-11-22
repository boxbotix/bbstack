#[cfg(all(feature = "bsp-ark-h7", feature = "bsp-lucid-h7"))]
compile_error!(
    "Enable only one board feature (`bsp-ark-h7` or `bsp-lucid-h7`); pass `--no-default-features` when selecting `bsp-lucid-h7`."
);

#[cfg(not(any(feature = "bsp-ark-h7", feature = "bsp-lucid-h7")))]
compile_error!("Enable one board feature: `bsp-ark-h7` (default) or `bsp-lucid-h7`.");

#[cfg(feature = "bsp-ark-h7")]
pub const BOARD_NAME: &str = "ARK Electronics FPV H7 (STM32H743IIK6)";

#[cfg(feature = "bsp-lucid-h7")]
pub const BOARD_NAME: &str = "Triumph Lucid H7 (STM32H743VIH6)";
