## ADDED Requirements

### Requirement: Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
`crates/bbdrv::ina238` (`#![no_std]`, `#![forbid(unsafe_code)]`) SHALL decode TI `INA238` (`0x45`, `0.1 mΩ` shunt) into `PowerTelemetry::{Unavailable, Sample { voltage_mv: u32, current_ma: Option<i32> }}`. `bbnav` SHALL read `/dev/i2c-1` non-blockingly (degrading to `Unavailable` when absent or off-Linux without altering Wire v7 or `CommandMux`), carry `power: PowerTelemetry` directly on `TrunkHealthSnapshot`, derive CLI fields, and emit deterministic domain defaults from `bbsim` in SITL.

#### Scenario: INA238 literal-oracle decoding, absent-bus degradation, trunk health carry, and deterministic SITL defaults
- **WHEN** `bbdrv::ina238` decodes `MANFID`/`DIEID`, `0.1 mΩ` `SHUNT_CAL`/`CONFIG`/`ADCCONFIG`, `VBUS` (`3.125 mV/LSB` from `0` to `75_000 mV` and negative clamp), and signed `CURRENT` (`6.25 mA/LSB` across positive, zero, and negative currents), and `bbnav` polls mock `Ina238Bus` fixtures (healthy, transient error, sustained NACK, config reset, absent `/dev/i2c-1`) alongside `bbsim` domain defaults in SITL
- **THEN** every decoded `voltage_mv` and `current_ma` matches independent hand-derived literal oracles, absent or NACKing devices report `PowerTelemetry::Unavailable` without failing startup or altering `CommandMux` or Wire v7, `TrunkHealthSnapshot` carries `power: PowerTelemetry` directly with derived CLI values, and SITL emits deterministic per-domain power defaults while test fixtures cover `Unavailable`, voltage-only, and full samples
