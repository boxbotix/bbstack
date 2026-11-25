# Proposal: `bbnav-trunk-rollout-deadman-35`

Track: design
Addresses: #35 (Parent epic: #30)
Author: gemini (gemini-4-carbon, medium)
Approved-by: coby (2026-11-25) sha256:17931ea9ec74

## Why
Cross-agent review of PR #65 at `60c4592` confirmed that delayed teleop producer expiry and pre-boot autonomous setpoint rejection are closed, and identified two remaining safety/rollout design gaps:
1. **Pre-reboot teleop stick retention past `300 ms`**: In `crates/bbnav/src/trunk.rs:527-542`, when a stick sample precedes MCU boot (`now_mcu_us.checked_sub(source_age_us)` is `None`) while `source_age_us <= 300_000 us`, substituting `estimated_mcu_us = 0` lets a single retained packet at `10 ms` MCU uptime with a `295 ms`-old stick keep commanding non-zero velocity past `300.001 ms` stick age (`15.001 ms` MCU uptime).
2. **Wire schema rollout contract**: Adding `producer_mcu_us` to `bbwire::CompanionCommand` (`crates/bbwire/src/lib.rs:117`) changed `WIRE_SCHEMA_HASH` (`0xa64aee57` -> `0xf4c37683`) while keeping `WIRE_PROTOCOL_VERSION = 2` and leaving the earlier compatibility statement in place, blocking mixed-build peers at `crates/bbwire/src/frame.rs:178-182` without an approved coordinated rollout bump.

## What Changes
- Resolve wire rollout policy (`OPEN-Q-1`): either bump `WIRE_PROTOCOL_VERSION` (`2 -> 3`) for explicit coordinated companion + MCU rollout, or revert `CompanionCommand` to Wire v2 (`0xa64aee57`) with conservative companion-side gating.
- Enforce the `300 ms` teleop stick deadman across MCU warm resets on a single retained frame (`OPEN-Q-2`): either carry relative `source_age_us` in `CompanionCommand` (Wire v3) so `CommandMux` expires retained pre-boot sticks at exact `300.001 ms` age, or conservatively clamp pre-boot teleop sticks to zero velocity on the companion.

## Decisions you are making by approving
- **Companion computer and flight controller run different software versions across an update:** When only one of the two boards has been updated across this change, under the coordinated protocol-bump option both endpoints reject the mismatched serial frames before decoding commands so the vehicle refuses companion control and remains disarmed on the ground (or under handheld radio override or flight-controller failsafe) until both boards are updated together, whereas under the mixed-build compatibility option older and newer builds continue exchanging frames using conservative companion-side timing gates.
- **Operator remote-control stick input captured shortly before a flight-controller warm reset:** When the flight controller warm-resets and re-synchronizes while a live companion relay forwards a stick sample captured less than three tenths of a second before that reset and no newer frame arrives before the stick's remaining lifetime expires, under the relative stick-age option the vehicle tracks the stick velocity only for its exact remaining fraction of three tenths of a second and then clamps motion to zero on the retained command, whereas under the conservative pre-reset option any stick sample older than the flight controller's current boot immediately commands zero velocity until a post-reset stick sample arrives.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `wire-link`: Align `bbwire` protocol version / rollout contract and `bbnav::trunk` pre-reboot stick encoding with the owner's `OPEN-Q-1` and `OPEN-Q-2` rulings.
- `crsf-mux`: Enforce exact `300_000 us` teleop stick deadman expiry on a single retained `CompanionCommand` across MCU warm resets alongside `200_000 us` producer liveness.

## Impact
- **Modified files**: `crates/bbwire/src/lib.rs`, `crates/bbcore/src/mux.rs`, `crates/bbnav/src/{trunk.rs,mavlink.rs,soak.rs}`, `crates/bbsim/src/fault_soak.rs`, `openspec/specs/{wire-link,crsf-mux}/spec.md`.
- **Safety & Determinism**: `#![no_std]`, `#![forbid(unsafe_code)]`, and zero `alloc` preserved across `bbcore`, `bbwire`, `bbcrsf`, and `bbpilot`.
