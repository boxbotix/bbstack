# Proposal: Gate-1 PhoneBot Biped & Indoor Rover Wi-Fi/HaLow teleop and bench integration

Track: `design` (modifies safety-path `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md`, extends `bblink-ipc`, `policy-runner`, and `wire-link`, and sets the Gate-1 hardware-evidence boundary)
Addresses: #168
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator sends legged posture commands or links ground and vehicle radio daemons:** stand, walk, and crouch-safe commands reuse the existing single-slot supervisory command table with crouch-safe treated as a stop below disarm and domain-mismatched commands rejected cleanly, while the radio link uses authenticated peer-to-peer network packets rather than importing an unaudited early mesh library or splitting posture into a competing queue.
- **When the vehicle radio daemon delivers commands to the companion controller:** the companion connects directly over a private local socket with mutual key authentication and no mesh-library dependency, preserving remaining command lifetimes across radio transit rather than translating commands through unauthenticated local network packets that drop lifetime budgets or weaken ground-station command rules.
- **When the companion receives motion, posture, arm, or disarm commands for a rover or biped:** startup and controller reboots stay passive until current-boot telemetry confirms the vehicle type, velocity stops clamp to zero motion once three hundred milliseconds elapse from creation (keeping a walking biped balanced in place), crouch-safe and disarm pause locomotion and request a smooth seven-hundred-millisecond crouch to zero motor power, and remote arming submits a one-shot request without bypassing any controller safety gate.
- **When closing this issue without physical bench hardware attached in this coding environment:** this change ships the full software integration, end-to-end host simulation tests, and a reproducible bench runbook with modelled baselines while tracking the four physical hardware measurements in a dedicated follow-up bench issue rather than holding the software out of the default branch until hardware assembly completes.

## Why

`crates/bblink` is currently a 3-line stub (`crates/bblink/src/main.rs:1-3`) and `crates/bbnav` has no consumer wired to `#128`'s ground-node IPC (`openspec/specs/bblink-ipc/spec.md`) for Gate-1 PhoneBot 13-DoF Biped (`#164`, `#165`) and Indoor Rover (`#98`) teleop, posture control, and telemetry. Gate 1 also requires a documented bench verification record (`docs/hardware/bench-verification-gate1.md`) that cleanly separates `modelled` / `compile-checked` evidence from physical `measured` hardware runs (`.agents/rules/safety-path.md` Rule 4).

## What Changes

- Implement `crates/bblink` (`#![forbid(unsafe_code)]`, `tokio`, `ed25519-dalek`): `#128` `0600` UDS ground IPC server (`--ground-ipc`), vehicle-local UDS server (`--vehicle-ipc`), authenticated UDP HaLow/Wi-Fi transport (`<= 383 B` `ENCRYPTED_MDU` RF payloads, replay counter, `370 B` HaLow COP fragmentation/reassembly, reserved P0 admission), and extend `0x03 SupervisoryCmd` with `7=Stand`, `8=Walk`, `9=CrouchSafe` (`BellyFlopPerch`).
- Add RNS-free `crates/bbnav/src/bblink_ipc.rs` and opt-in `bbnav trunk --bblink-ipc` (mutually exclusive with `--bench-hold` and `--mavlink-udp`, combinable with `--policy-onnx` + `--policy-config`): end-to-end `300 ms` deadman preservation, Indoor Rover teleop/hold/arm/disarm, Biped `Stand`/`Walk`/`CrouchSafe`/`Arm`/`Disarm` coordination over `PolicySupervisor`, and `0xB1` `UxsTelemetry` back to `bblink`.
- Add end-to-end host duplex/UDS/UDP integration tests (including 13-DoF `Biped` `VirtualReflexNode` mid-walk companion kill -> `700 ms` `P1_CROUCH_SAFE` -> `0 W` and Rover `300 ms` deadman) and `docs/hardware/bench-verification-gate1.md`.

Out of scope: modifying `bbcore`, `bbwire`, `bbcrsf`, `bbdxl`, or `firmware/bbpilot`; importing unaudited `Reticulum-rs` (`0.1.0`); `RNodeInterface` LoRa serial hardware driver (Phase 4); lifting `board.enforce_disarmed()` (`PE6` high-Z) on bench firmware.

## Capabilities

- Modified capabilities: `bblink-ipc`, `policy-runner`, `wire-link`

## Impact

- Modified crates: `crates/bblink` (`Cargo.toml`, `src/`), `crates/bbnav` (`Cargo.toml`, `src/lib.rs`, `src/main.rs`, `src/trunk.rs`, `src/policy.rs`, `src/mavlink.rs`, new `src/bblink_ipc.rs`, `tests/`).
- New documentation: `docs/hardware/bench-verification-gate1.md`.
- Gate files touched: none.
