# dxl-bus Specification

## Purpose
TBD - created by archiving change bbdxl-jointbus-164. Update Purpose after archive.

## Requirements

### Requirement: Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 codec (`crates/bbdxl`)
`crates/bbdxl` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` with zero heap allocation and zero board/pin/chip strings (gated in `Taskfile.yml` `check:nostd` and `tools/check_boundary.sh`), carry Tier-1 Apache-2.0 `ROBOTIS-GIT/DynamixelSDK` attribution in `THIRD_PARTY_NOTICES`, and implement Protocol 2.0 byte-stuffing (`0xFF 0xFF 0xFD`), `CRC-16` (`0x8005`), `Sync Write (0x83)`, `Sync Read (0x82)`, streaming `Status (0x55)` decode, and `XL430-W250-T` conversions.

#### Scenario: Independent bitwise CRC-16, byte-stuffing, Sync Write/Read framing, and sliding Status resync parity
- **WHEN** `bbdxl` encodes `Sync Write (0x83)` (`Torque Enable` Addr `64`, `Goal Position` Addr `116`, including `0xFF 0xFF 0xFD` payloads) and `Sync Read (0x82)` (`Addr 128`, `8 B` across `IDs 1..=13`)
- **AND** decodes chunked `Status (0x55)` streams containing stuffed `0xFF 0xFF 0xFD 0xFD` bytes, leading noise, corrupted CRCs, and `XL430-W250-T` tick/velocity bounds (`0..=4095`, `2048 = 0 rad`, `0.229 rpm/LSB`)
- **THEN** every frame's `CRC-16` matches an independent bitwise `0x8005` oracle and Protocol 2.0 golden packets with exact stuffing/length accounting
- **AND** corrupted `Status` bytes resynchronize one byte at a time without losing the next valid frame, while non-finite or out-of-range `XL430` inputs are rejected

### Requirement: `#![no_std]` `JointBus` trait and single-table `LeggedPostureSupervisor` (`crates/bbcore/src/legged.rs`)
`bbcore::legged` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` with zero heap allocation, define `JointOutputMode`, `JointAxisTarget`, `JointBusCommand`, `JointBusTelemetry`, and `JointBus`, and implement `LeggedPostureSupervisor` (`step_legged_reflex`) obeying transition table rows `T0..T9` in `design.md`: single-owner `700 ms` damped cosine crouch to `TorqueOff`, same-tick RC `arm == false` veto, `Biped` stand lockout, `Quadruped` centered-stick stand gate, and active-rail VBUS latch.

#### Scenario: Transition table rows `T0..T9` enforce non-preemptible 700 ms crouch, same-tick RC veto, stand gates, VBUS latch, and post-failsafe disarm
- **WHEN** `step_legged_reflex` exercises `Biped` and `Quadruped` across rows `T0..T9` (mid-crouch repeated triggers, recovered companion targets, stand requests, and same-tick RC `arm == false` in every phase)
- **AND** exercises `Biped` `P1` stand lockout, `Quadruped` deflected vs centered `P1` entry, continuous-`P1` stick movement, exit continuity clear, 1-rail (`10_200 mV`) vs 2-rail (`15_300 mV`) VBUS rebound, and post-failsafe `700 ms` completion
- **THEN** the `700 ms` cosine trajectory matches `q_start + s(t) * (Q_BELLY_REST - q_start)` (`tau_ff = 0`) within `1e-5` without restarting or cancelling, and RC `arm == false` cuts to `TorqueOff (0 W)` on the same tick in every phase
- **AND** `Biped` never enters `Standing`, `Quadruped` gates every fresh `P1` entry on centered sticks (`|roll|,|pitch|,|yaw| <= 0.05`) while holding `q_stand_neutral` steady during continuous `P1`
- **AND** active-rail VBUS cutoff ignores an absent second rail when `active_vbus_rails == 1`, stays latched across rebound until disarmed healthy, and post-failsafe `TorqueOff` disarms `CommandMux` until a fresh arm cycle

### Requirement: `XL430-W250-T` voltage and temperature `Sync Read` decoding (`crates/bbdxl`)
`crates/bbdxl` (`#![no_std]`, `#![forbid(unsafe_code)]`, zero heap, zero board/pin strings) SHALL add one `19 B` `Sync Read (0x82)` (`Addr 128..=146`) decoding `Present Input Voltage` (`Addr 144`, `2 B` LE, `0.1 V/LSB -> mV`, `0..=655`) and `Present Temperature` (`Addr 146`, `1 B`, `0..=127 °C`) alongside velocity and position, preserving `8 B` APIs, setting rail 0 to the current cycle's minimum valid response (`0 mV` if none, no stale substitution), and keeping missing IDs faulted.

#### Scenario: Independent literal-oracle `19 B` `Sync Read` encoding, voltage/temperature bounds, and minimum-rail aggregation
- **WHEN** `bbdxl` encodes `Sync Read (0x82)` (`Addr 128`, `19 B` across `IDs 1..=13`) and decodes `Status (0x55)` replies across voltage (`0`, `102`, `111`, `655`, `656`) and temperature (`0`, `25`, `80`, `127`, `128`) boundaries
- **AND** collects multi-servo replies across all-healthy, single-servo `<= 10_200 mV` sag, partial timeout, and all-silent windows
- **THEN** encoded frames match the independent bitwise `CRC-16` (`0x8005`) oracle, valid inputs decode exact `mV` and `°C`, and out-of-range or wrong-length payloads return typed `DxlError` rejections
- **AND** `min_seen_vbus_mv()` returns the lowest valid responding servo voltage in that cycle (or `0 mV` when zero respond, never stale voltage) while keeping missing servos marked with `DXL_FAULT_TIMEOUT_BIT`

### Requirement: Single-process Linux `U2D2` `100 Hz` `Biped` `JointBus` runner and FTDI `1 ms` latency (`crates/bbnav`)
`crates/bbnav` SHALL provide an opt-in single-process Linux `U2D2` `JointBus` runner (`2,000,000` bps `8N1`, `FlowControl::None`, exclusive lock, `100 Hz` `Sync Write` + `Sync Read (19 B)`) checking Linux FTDI sysfs `latency_timer` before start (accepting existing read-only `1`, setting and reading back `1` if `> 1`, failing on missing/unreadable/invalid/unwritable), paired with unmodified `bbcore::step_legged_reflex`, keeping disarmed startup, passive soak, and inactive joints torque-off.

#### Scenario: Fail-closed FTDI `1 ms` latency enforcement and passive disarmed `100 Hz` soak
- **WHEN** the FTDI latency verifier checks read-only `1 ms`, writable `16 ms`, unwritable `16 ms` (`EACCES`), `0`/invalid, and missing/non-FTDI sysfs paths, and the `100 Hz` `U2D2` runner runs in standalone passive soak or with `ARK FPV` `McuTelemetry.armed == false`
- **THEN** existing read-only `1 ms` and writable `16 -> 1 ms` succeed while unwritable `> 1`, invalid, or missing/non-FTDI paths fail closed before loop or `.mcap` start
- **AND** disarmed startup and passive soak stream `100 Hz` `JointTelemetry` with `Torque Enable = 0`

### Requirement: `U2D2` `Biped` active-stop crouch outcomes and crash boundary (`crates/bbnav`)
From active `U2D2` control, remote `ARK` disarm (via local companion `Disarm`, no synthetic RC-low), `>= 300 ms` `Walk` silence, `bblink` loss, `Disarm`, `CrouchSafe`/`Hold`, `ARK` override, `UART7` timeout/reboot, rail `<= 10_200 mV` (or no replies), and bounded `SIGINT`/`SIGTERM` SHALL drive `700 ms` `P1_CROUCH_SAFE` -> `Torque Enable = 0` and local disarm (`T0` kept for real local RC-low/disarmed); docs SHALL state `kill -9`/freeze/USB cut holds last goal.

#### Scenario: Active-stop triggers drive `700 ms` `P1_CROUCH_SAFE` cosine crouch to `Torque Enable = 0` while real `T0` stays same-tick
- **WHEN** the active `100 Hz` `U2D2` runner faces remote `ARK` armed-to-disarmed, `>= 300 ms` `Walk` silence, `bblink` unavailable/disconnect, `Disarm`, `CrouchSafe`/`Hold`, `DirectCrsfOverride`, `UART7` timeout/reboot, `<= 10_200 mV` sag (with rebound), repeated triggers mid-crouch, and bounded `SIGINT`/`SIGTERM`, plus real local RC-low or already-disarmed local mux
- **THEN** every active-stop trigger blocks new motion immediately, drives the non-preemptible `700 ms` damped cosine crouch (`<= 1e-5` vs oracle) without restart, writes `Torque Enable = 0`, and disarms locally requiring a fresh arm cycle
- **AND** rail sag stays latched across rebound until disarmed healthy, `Stand` and non-`U2D2` behavior stay intact, real local RC-low or disarmed mux retains `T0` same-tick `TorqueOff`, and clean shutdown bounds waiting for `Torque Enable = 0`
