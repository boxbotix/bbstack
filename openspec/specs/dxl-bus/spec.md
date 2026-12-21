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
