# Proposal: Gate-1 PhoneBot Biped & Indoor Rover IP-mesh HaLow teleop and bench integration

Track: `design` (modifies safety-path `crates/bbnav/src/trunk.rs` per `.agents/rules/safety-path.md`, extends `bblink-ipc`, `policy-runner`, and `wire-link`, and sets the Gate-1 hardware-evidence boundary)
Addresses: #168
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:e967cd1bc7a6

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When an operator sends legged posture commands or links ground and vehicle IP-mesh daemons:** stand, walk, and crouch-safe commands reuse the existing single-slot supervisory command table with crouch-safe treated as a stop below disarm and domain-mismatched commands rejected cleanly, while authenticated plain IP/UDP packets carry one unfragmented C2 or telemetry frame of at most 383 bytes with traffic classes restricted to commands/telemetry and link control, binding route, traffic class, a fresh responder session nonce confirmed once per exchange without resetting state on duplicates, sequence, timing, and payload together, rejecting stale sessions across restart, and dropping retired peer-sync, fragmentation, airtime-reservation, and LoRa tier-3 paths in line with the approved IP-mesh communications spec.
- **When the vehicle daemon relays timed commands to the companion controller:** the vehicle daemon sends 17-byte link state and commands over a private mutually authenticated local socket (max payload 281 bytes) and receives vehicle telemetry and command rejections back with no mesh-library dependency, bounding ground time at receipt from the causal upper clock sample plus guard and worst-case skew from ping start through receipt, rejecting expired or unbounded commands, converting positive remaining ground time down to a conservative vehicle duration at maximum relative clock rate, and preserving that absolute vehicle deadline across the local socket rather than fabricating an earlier creation time or using unauthenticated local network packets.
- **When the companion receives motion, posture, arm, or disarm commands for a rover or biped:** startup and controller reboots stay passive until current-boot telemetry confirms the vehicle type, at or past three hundred milliseconds (even with no next packet) a rover commands zero velocity and a walking biped supplies zero motion twist, leaving or entering walk invalidates queued pre-entry velocity on the ground and clears active twist on the vehicle so re-entry needs fresh input, crouch-safe and disarm immediately request the seven-hundred-millisecond crouch to zero motor power (with disarm on disarm), and pending remote arm requests carry their absolute expiry and discard at serial dispatch if expired or if the controller rebooted.
- **When landing the software and bench runbook before physical Gate-1 hardware measurements are recorded:** this pull request addresses the issue by landing the verified software, host tests, and labelled bench runbook ("Planned per-node router: GW7200 with GW16167, running batman-adv on OpenWrt, unverified pending a three-node bench check.") independently while keeping the issue open for recorded serial soak, turnaround waveform, companion inference cadence, and live mid-walk kill results rather than closing the issue on empty measurement slots or holding all software out of the default branch.

## Why

`openspec/specs/bblink-ipc/spec.md` (amended by `2026-12-21-comms-pivot-ip-mesh`) defines `crates/bblink` as a plain IP/UDP C2+telemetry daemon (`17 B` `LinkState`, `payload_len <= 281`, no Channel 1 COP, no fragmentation, no airtime reservation, no LoRa tier `3`, no Reticulum). PR `#207` implemented `#168` against the pre-pivot spec; per owner-approved `OPEN-Q-6` Option `6A`, this proposal refresh aligns `#168` to the IP-mesh `bblink-ipc` contract so retired COP/fragmentation/airtime/LoRa code and citations are deleted before cross-provider review, while preserving Gate-1 PhoneBot 13-DoF Biped (`#164`, `#165`) and Indoor Rover (`#98`) safety-path teleop and the labelled bench runbook (`docs/hardware/bench-verification-gate1.md`).

## What Changes

- Align `crates/bblink` (`#![forbid(unsafe_code)]`, `tokio`, `ed25519-dalek`) to the IP-mesh `bblink-ipc` spec: `0600` UDS ground (`--ground-ipc`) and vehicle (`--vehicle-ipc`) servers with `17 B` `LinkState` (`link_tier` in `{2, 0xFF}`) and `payload_len <= 281`, authenticated unfragmented plain IP/UDP envelope (`<= 383 B` inner, `traffic_class` `0x00=uxs_c2` and `0xFF=link_ctrl` only), responder-nonce session ID committed once per pending exchange, causal upper `t1`-to-receipt `ClockSync` bounds + down-rounded vehicle durations, ground-side pre-entry velocity invalidation on `Walk`, `0x03 SupervisoryCmd` `7=Stand`/`8=Walk`/`9=CrouchSafe`, and deletion of retired `fragment.rs`, Channel 1 COP, `P1`/`P2` queues, `t_next_p0` admission, `[0;16]` `LinkState`, and LoRa tier `3`.
- Align RNS-free `crates/bbnav/src/bblink_ipc.rs` (`17 B` `LinkState`, `payload_len <= 281`, `Unavailable` tier velocity rejection), keep absolute-expiry pending `Arm` dispatch discard in `crates/bbnav/src/trunk.rs` and opt-in `bbnav trunk --bblink-ipc` (combinable with `--policy-onnx` + `--policy-config`): `>= 300 ms` zero velocity/twist with no next packet, `Walk` exit twist clear, Rover & Biped posture/arm/disarm arbitration, and `0xB1` `UxsTelemetry` return.
- Update host tests (removing the 7 retired `bblink-ipc` citations in `crates/bblink/tests/bblink_ipc_rf.rs`, verifying `17 B` `LinkState`, `payload_len <= 281`, retired `0x01` channel/class rejection, causal `ClockSync` expiry, pending `Arm` dispatch discard, `Walk -> Stand -> Walk` invalidation, `>= 300 ms` boundary with scheduling delay, and 13-DoF `Biped` mid-walk kill -> `700 ms` `P1_CROUCH_SAFE` -> `0 W`) and update `docs/hardware/bench-verification-gate1.md` with: "Planned per-node router: GW7200 with GW16167, running batman-adv on OpenWrt, unverified pending a three-node bench check."; PR `#207` keeps `Addresses #168`.

Out of scope: modifying `bbcore`, `bbwire`, `bbcrsf`, `bbdxl`, or `firmware/bbpilot`; Reticulum (`RNS`), `RNodeInterface`, LoRa drivers, or Channel 1 COP sync; router OS/batman-adv images; lifting `board.enforce_disarmed()` (`PE6` high-Z) on bench firmware.

## Capabilities

- Modified capabilities: `bblink-ipc`, `policy-runner`, `wire-link`

## Impact

- Modified crates: `crates/bblink` (`Cargo.toml`, `src/` — deleting `src/fragment.rs`, `tests/`), `crates/bbnav` (`Cargo.toml`, `src/lib.rs`, `src/main.rs`, `src/trunk.rs`, `src/policy.rs`, `src/mavlink.rs`, `src/bblink_ipc.rs`, `tests/`).
- Documentation: `docs/hardware/bench-verification-gate1.md`.
- Gate files touched: none.
