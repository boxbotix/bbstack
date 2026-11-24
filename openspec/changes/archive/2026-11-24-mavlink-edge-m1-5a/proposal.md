# Proposal: `mavlink-edge-m1-5a` — Clean-Room MAVLink v2 (`0xB1`) Edge Codec, Rate Scheduler & Command Translator

Track: `design` (introduces canonical `openspec/specs/mavlink-edge/spec.md`, defines the `bbnav` <-> `boxbotix/bbops` `0xB1` wire contract, and governs companion command staging into the trunk/mux safety path)
Addresses: #23, #41 (Parent epic: #21 — Milestone `M1.5a`; cross-repo contract with `boxbotix/bbops#4`–`bbops#11`)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-11-24) sha256:83399003106f

## Why

`crates/bbnav/src/main.rs:61-110` currently runs only `soak` and `trunk` (`crates/bbnav/src/trunk.rs:380-514`), while `boxbotix/bbops` (`bbops#4`–`bbops#6`, `bbops#10`–`bbops#11`) consumes and emits the 9-message `0xB1` MAVLink v2 (`0xFD`, MIT `minimal.xml` + `common.xml`) edge contract. Delivering a deterministic, sans-I/O codec, `LinkTier`-aware scheduler, and fail-closed command translator in `crates/bbnav/src/mavlink.rs` closes `#23` (`M1.5a`) and unblocks `#24` (`M1.5b` after Epic `#30`) without leaking MAVLink into any `#![no_std]` crate.

## What Changes

- Add `crates/bbnav/src/mavlink.rs` (`crates/bbnav/src/lib.rs:3-18`) implementing clean-room MAVLink v2 (`0xFD`, MIT `minimal.xml` + `standard.xml` + `common.xml` 9-message allowlist `#0, #1, #31, #32, #33, #76, #77, #84, #253`; zero `ardupilotmega`) framing (`OPEN-Q-1`) and lossless pack/unpack of the 32-bit `0xB1` `HEARTBEAT.custom_mode` bitfield.
- Add a deterministic `now_us` outbound scheduler (`1 Hz` `#0` + instant `#0`/`#253` transition bursts, `2 Hz`/`0.2 Hz` `#1`, `20 Hz`/`1 Hz` `#31` & `#32`, `5 Hz`/`1 Hz` `#33`) gated on `Some(...)` pose samples (`OPEN-Q-3`) and tracking explicit sample receipt timestamps (`telemetry_rx_us`, `GroundContact`) so polling never refreshes stale attitude or ground observations.
- Separate "no companion command staged" (`None`) from disarm intent on the trunk streaming accessor, enforce ingress bind trust (`EdgeIngress` per `#41` / `OPEN-Q-5`), and enforce MCU-honest arm/disarm/mode translation (`OPEN-Q-2`, `OPEN-Q-4`) plus `300 ms` teleop deadman clamping and `SitlLocal`-only `MAV_CMD_USER_1 (31010)` directives.

## Decisions you are making by approving

- **Companion starts or restarts while the vehicle is already flying under safety-pilot RC override, then the pilot hands control back to the companion before any operator command arrives:** The companion sends trunk heartbeats only and no disarm command; the vehicle enters the MCU's position-hold failsafe with motors/propulsion kept running rather than cutting propulsion in mid-air.
- **An operator sends a MAVLink arm command before the dedicated one-shot trunk arm frame lands (`#31`/`#34`):** The companion replies denied and forwards nothing to the MCU; a disarmed vehicle stays disarmed with motors stopped, and an armed vehicle continues its current flight state.
- **An operator sends a MAVLink disarm command before MCU-enforced ground detection and controlled descent land (`#31`–`#34`) (`OPEN-Q-4`):** Under Option A (recommended), the companion replies denied and sends no motor-cut command over the trunk so a delayed RC handover or lift-off race cannot cut motors in mid-air, keeping physical disarm on the 2.4 GHz RC arm switch until `#31`–`#34` land. Under Option B, a single non-retained disarm is emitted once (never replayed on later trunk ticks) only when fresh telemetry confirms ground contact and the companion already holds active control.
- **An operator sends a MAVLink mode switch requesting the disarmed mode:** The companion replies denied and leaves the staged command unchanged, preventing mode changes from cutting propulsion.
- **Serial trunk pongs keep the link healthy while telemetry stops updating for more than 200 ms:** Outbound MAVLink polls do not refresh the old telemetry timestamp; body-relative velocity commands are ignored until a genuinely new attitude frame arrives, leaving prior control unchanged (or clamping teleop velocity to zero after 300 ms).
- **Any command or velocity packet arrives on an unsigned non-loopback network UDP bind (`OPEN-Q-5`, `#41`):** Under Option A (recommended), the companion denies or drops every inbound command and velocity setpoint without forwarding anything to the MCU, keeping the vehicle on its existing trajectory/state until MAVLink v2 packet signing is implemented.

## Capabilities

### New Capabilities
- `mavlink-edge`: Clean-room MAVLink v2 (`0xFD`) 9-message codec, `0xB1` `HEARTBEAT.custom_mode` bitfield, `LinkTier` scheduler, `EdgeIngress` network gate, and fail-closed command translator in `bbnav`.

### Modified Capabilities
- None (`bbcore`, `bbwire`, `bbcrsf`, and `firmware/bbpilot` remain untouched and 100% MAVLink-free).

## Impact

- `crates/bbnav/src/{lib.rs,mavlink.rs}` and `THIRD_PARTY_NOTICES` (`0` new Cargo dependencies; strictly MIT `mavlink/mavlink` schema attribution per `PROVENANCE.md:14`). Closes `#23` and enforces `#41` ahead of `#30` and `#24`.
