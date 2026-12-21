# Proposal: Gate-1 PhoneBot Biped & Indoor Rover Wi-Fi/HaLow teleop and bench integration

Track: `design` (modifies safety-path `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md`, extends `bblink-ipc`, `policy-runner`, and `wire-link`, and sets the Gate-1 hardware-evidence boundary)
Addresses: #168
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator sends legged posture commands or links ground and vehicle radio daemons:** stand, walk, and crouch-safe commands reuse the existing single-slot supervisory command table with crouch-safe treated as a stop below disarm and domain-mismatched commands rejected cleanly, while every authenticated radio packet binds route, traffic class, active negotiated peer session, sequence, timing, and payload together, rejects stale sessions across restart, distinguishes map traffic from commands before decoding, and accounts for the complete packet in scheduling rather than importing an unaudited early mesh library or splitting posture into a competing queue.
- **When the vehicle radio daemon relays timed commands to the companion controller:** the vehicle daemon sends link state and commands over a private mutually authenticated local socket and receives vehicle telemetry and command rejections back with no mesh-library dependency, using continuous peer ping-pong clock bounds to conservatively bound elapsed time from ground creation through radio delivery (including clock uncertainty), forwarding only conservative remaining lifetimes, rejecting expired or unbounded ages, and never restarting a deadline rather than reconstructing expiry from receipt time or using unauthenticated local network packets.
- **When the companion receives motion, posture, arm, or disarm commands for a rover or biped:** startup and controller reboots stay passive until current-boot telemetry confirms the vehicle type, at or past three hundred milliseconds from creation (even with no next packet) a rover commands zero velocity and a walking biped supplies zero motion twist, leaving walk clears any prior twist so re-entry needs fresh motion input, crouch-safe and disarm immediately request the seven-hundred-millisecond crouch to zero motor power (with disarm on disarm), and remote arming submits a one-shot request without bypassing any controller safety gate.
- **When landing the software and bench runbook before physical Gate-1 hardware measurements are recorded:** this pull request addresses the issue by landing the verified software, host tests, and labelled bench runbook independently while keeping the issue open for recorded serial soak, turnaround waveform, companion inference cadence, and live mid-walk kill results rather than closing the issue on empty measurement slots or holding all software out of the default branch.

## Why

`crates/bblink` is currently a 3-line stub (`crates/bblink/src/main.rs:1-3`) and `crates/bbnav` has no consumer wired to `#128`'s ground-node IPC (`openspec/specs/bblink-ipc/spec.md`) for Gate-1 PhoneBot 13-DoF Biped (`#164`, `#165`) and Indoor Rover (`#98`) teleop, posture control, and telemetry. Issue `#168` also requires recorded Gate-1 hardware verification (`docs/hardware/bench-verification-gate1.md`) that keeps `modelled` / `compile-checked` baselines strictly separate from `measured` hardware observations (`.agents/rules/safety-path.md` Rule 4).

## What Changes

- Implement `crates/bblink` (`#![forbid(unsafe_code)]`, `tokio`, `ed25519-dalek`): `#128` `0600` UDS ground (`--ground-ipc`) and vehicle (`--vehicle-ipc`) servers, authenticated UDP Wi-Fi/HaLow transport binding route, traffic class, negotiated session, sequence, timing, and `<= 383 B` inner payload with peer `ClockSync` conservative lifetime bounds, and extend `0x03 SupervisoryCmd` with `7=Stand`, `8=Walk`, `9=CrouchSafe` (`BellyFlopPerch`).
- Add RNS-free `crates/bbnav/src/bblink_ipc.rs` and opt-in `bbnav trunk --bblink-ipc` (mutually exclusive with `--bench-hold` and `--mavlink-udp`, combinable with `--policy-onnx` + `--policy-config`): conservative end-to-end `300 ms` deadman (`>= 300 ms` zero velocity/twist with no next packet), `Walk` exit twist clearing, Indoor Rover & Biped posture/arm/disarm arbitration, and `0xB1` `UxsTelemetry` back to `bblink`.
- Add end-to-end host tests (independent host clock origins + post-signing RF delay, both `0x02` traffic classes, old-session rejection, `>= 300 ms` boundary with downstream scheduling delay, and 13-DoF `Biped` mid-walk kill -> `700 ms` `P1_CROUCH_SAFE` -> `0 W`) and labelled `docs/hardware/bench-verification-gate1.md`; PR `#207` uses `Addresses #168` to keep `#168` open for live hardware capture.

Out of scope: modifying `bbcore`, `bbwire`, `bbcrsf`, `bbdxl`, or `firmware/bbpilot`; importing unaudited `Reticulum-rs` (`0.1.0`); `RNodeInterface` LoRa serial driver (Phase 4); lifting `board.enforce_disarmed()` (`PE6` high-Z) on bench firmware.

## Capabilities

- Modified capabilities: `bblink-ipc`, `policy-runner`, `wire-link`

## Impact

- Modified crates: `crates/bblink` (`Cargo.toml`, `src/`), `crates/bbnav` (`Cargo.toml`, `src/lib.rs`, `src/main.rs`, `src/trunk.rs`, `src/policy.rs`, `src/mavlink.rs`, new `src/bblink_ipc.rs`, `tests/`).
- New documentation: `docs/hardware/bench-verification-gate1.md`.
- Gate files touched: none.
