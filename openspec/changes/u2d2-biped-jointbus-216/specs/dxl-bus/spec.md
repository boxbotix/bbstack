## ADDED Requirements

### Requirement: `XL430-W250-T` voltage and temperature `Sync Read` decoding (`crates/bbdxl`)
`crates/bbdxl` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero heap, zero board/pin strings) SHALL add a single `19 B` `Sync Read (0x82)` (`Addr 128..=146`) decoding `Present Input Voltage` (`Addr 144`, `2 B` LE, `0.1 V/LSB -> mV`, `0..=655`) and `Present Temperature` (`Addr 146`, `1 B`, `0..=127 °C`) alongside velocity and position, preserving `8 B` APIs and exposing minimum seen rail voltage (`0 mV` if none respond).

#### Scenario: Independent literal-oracle `19 B` `Sync Read` encoding, voltage/temperature bounds, and minimum-rail aggregation
- **WHEN** `bbdxl` encodes `Sync Read (0x82)` (`Addr 128`, `19 B` across `IDs 1..=13`) and decodes `Status (0x55)` replies across voltage (`0`, `102`, `111`, `655`, `656`) and temperature (`0`, `25`, `80`, `127`, `128`) boundaries
- **AND** collects multi-servo replies across all-healthy, single-servo `<= 10_200 mV` sag, partial timeout, and all-silent windows
- **THEN** encoded frames match the independent bitwise `CRC-16` (`0x8005`) oracle, valid inputs decode exact `mV` and `°C`, and out-of-range or wrong-length payloads return typed `DxlError` rejections
- **AND** `min_seen_vbus_mv()` returns the lowest responding servo voltage (or `0 mV` when zero servos respond) while marking missing servos with `DXL_FAULT_TIMEOUT_BIT`

### Requirement: Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
`crates/bbnav` SHALL provide an opt-in single-process Linux `U2D2` `JointBus` runner (`2,000,000` bps `8N1`, `FlowControl::None`, exclusive lock, `100 Hz` `Sync Write` + `Sync Read (19 B)`) verifying/enforcing Linux FTDI sysfs `latency_timer = 1 ms` fail-closed before start, paired with unmodified `bbcore::step_legged_reflex` and staying `Torque Enable = 0` (`0 W`) whenever `ARK FPV` `McuTelemetry.armed == false`.

#### Scenario: Fail-closed FTDI `1 ms` latency enforcement and passive disarmed `100 Hz` soak
- **WHEN** the FTDI latency verifier checks `1 ms`, writable `16 ms`, unwritable `16 ms` (`EACCES`), and missing/non-FTDI sysfs paths, and the `100 Hz` `U2D2` runner runs over a mock serial bus with `ARK FPV` `McuTelemetry.armed == false`
- **THEN** only verified `latency_timer == 1 ms` succeeds while unwritable or non-FTDI paths fail closed before loop start
- **AND** disarmed soak streams `100 Hz` `JointTelemetry` with `Torque Enable = 0` (`0 W`)

### Requirement: `U2D2` `Biped` physical fault-to-crouch outcomes and crash boundary (`crates/bbnav`)
When armed on `U2D2`, `>= 300 ms` `bblink` deadman, `Disarm`, `CrouchSafe`, `ARK FPV` RC override or RC disarm (`armed == false`), `UART7` trunk timeout/reboot, `<= 10_200 mV` rail sag, and clean `SIGINT`/`SIGTERM` shutdown SHALL drive `700 ms` `P1_CROUCH_SAFE` cosine crouch then `Torque Enable = 0` (`0 W`) and disarm; docs SHALL state that `kill -9 bbnav`, CM5 freeze, or USB disconnect holds last `Goal Position` until the `11.1 V` hub switch is cut.

#### Scenario: All seven fault and shutdown triggers drive `700 ms` `P1_CROUCH_SAFE` cosine crouch to `0 W`
- **WHEN** the armed `100 Hz` `U2D2` runner faces each trigger: `>= 300 ms` `bblink` deadman, `Disarm`, `CrouchSafe`, `DirectCrsfOverride`, `McuTelemetry.armed == false`, `UART7` timeout/reboot, `<= 10_200 mV` sag (with rebound), and `SIGINT`/`SIGTERM`
- **THEN** every trigger drives the `700 ms` damped cosine crouch matching an independent oracle within `1e-5`, then writes `Torque Enable = 0` (`0 W`) and disarms the local mux
- **AND** rail sag stays latched across voltage rebound until disarmed healthy, while clean shutdown waits for `Torque Enable = 0` within a bounded deadline
