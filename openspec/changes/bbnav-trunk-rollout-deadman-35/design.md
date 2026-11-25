# Design: `bbnav-trunk-rollout-deadman-35`

Architect: gemini (gemini-4-carbon, medium)

## Context
Live codebase inventory on `gemini/bbnav-trunk-liveness-35` at `60c4592` (`git log -S 'encode_command_staged'` confirming `encode_command_staged` and `producer_mcu_us` were introduced in `544186f` with zero external callers):
- **Pre-reboot stick retention past `300 ms`**: `CompanionTrunkCore::encode_command_staged` (`crates/bbnav/src/trunk.rs:527-542`) checks `now_mcu_us.checked_sub(source_age_us)`. When `source_age_us` (`295_000 us`) exceeds `now_mcu_us` (`10_000 us` after MCU warm reset) while `source_age_us <= TELEOP_DEADMAN_US` (`300_000 us`), line `530-531` emits `(0, mode)` with non-zero velocity. `CommandMux::step` (`crates/bbcore/src/mux.rs:1436`) then evaluates `is_fresh(now_us, 0, 300_000)`, which stays `true` at `now_us = 15_001` (`stick_age == 300_001 us`) because for every unsigned `x: u64`, `15_001_u64.saturating_sub(x) <= 15_001 < 300_000`.
- **Wire schema rollout mismatch**: Adding `producer_mcu_us: u64` to `CompanionCommand` (`crates/bbwire/src/lib.rs:115-120`) changed `WIRE_SCHEMA_HASH` (`0xa64aee57` -> `0xf4c37683`) while `WIRE_PROTOCOL_VERSION` stayed `2` (`crates/bbwire/src/lib.rs:62`). Because `decode_verified_payload` (`crates/bbwire/src/frame.rs:167-182`) checks both `WIRE_PROTOCOL_VERSION` and `WIRE_SCHEMA_HASH` on every `Ping`, `Pong`, `Hello`, `Command`, and `Telemetry` frame before `postcard` deserialization, mixed `#34`/`#36` and `#35` peers reject all frames with `DecodeError::SchemaMismatch`, contradicting the compatibility statement in `openspec/changes/archive/2026-11-25-bbnav-trunk-liveness-35/proposal.md:36`.
- **Standing rulings respected**: `#31` (`MuxCommand` + launch latch), `#32` (`RcPolicy` + pre-arm source gate), `#34` (pre-deserialize version/schema/direction checks), `#35` (`OPEN-Q-1..3` in `sha256:9e44854b0db6`), `#36` (`bbpilot` fault/IWDG1), `#41` (`mavlink` starts `None`).

## Goals / Non-Goals
- **Goals**: (1) Guarantee a single retained `TeleopVelocity` frame never commands non-zero velocity past `300_000 us` true stick age across MCU warm resets; (2) preserve exact `<= 200_000 us` producer-staging failsafe deadlines; (3) align `bbwire` framing, tests, and rollout contract explicitly for old/new and new/new peers.
- **Non-Goals**: Altering `CRSF_TIMEOUT_US` (`150 ms`), `COMPANION_TIMEOUT_US` (`200 ms`), `TELEOP_DEADMAN_US` (`300 ms`), or `FailsafeAction` vehicle dynamics.

## Decisions

### Decision 1 (`OPEN-Q-1`): Wire Rollout Policy — Coordinated Wire v3 vs Mixed-Build Wire v2
- **Option A (Recommended) — Bump `WIRE_PROTOCOL_VERSION` (`2 -> 3`) for explicit coordinated companion + MCU rollout:**
  - Increment `WIRE_PROTOCOL_VERSION` to `3` (`crates/bbwire/src/lib.rs:62`) alongside the updated `CompanionCommand` schema. Mixed v2 (`#34`/`#36`) and v3 (`#35`) peers fail closed at byte `0` (`crates/bbwire/src/frame.rs:167-170`) with `DecodeError::UnsupportedVersion(2)` (`schema_mismatch_count` incremented, `ClockSync` unlocked, `CommandMux` held in `McuFailsafe` or `DirectCrsfOverride`), while v3/v3 peers interoperate with exact producer and stick timing. Update PR #65 rollout notes accordingly.
  - *Cost / blast radius*: `crates/bbwire/src/lib.rs` version constant + golden vectors and mixed v2/v3 peer tests (~35 LOC).
  - *Forecloses*: Partial single-side upgrades where only `bbnav` or only `bbpilot` is updated across `#35`.
- **Option B — Preserve mixed-build Wire v2 (`WIRE_PROTOCOL_VERSION = 2`, `WIRE_SCHEMA_HASH = 0xa64aee57`) with conservative companion gating:**
  - Revert `bbwire::CompanionCommand` to `{ seq, estimated_mcu_us, mode }` (`0xa64aee57`) so v2 peers interoperate; suppress delayed lock/re-lock `TeleopVelocity` emissions on `bbnav::trunk` and pair with `OPEN-Q-2` Option B.
  - *Cost / blast radius*: Reverts `bbwire`/`bbcore` command struct delta (~120 LOC), but any sub-timeout UART/CTS write stall (`<= 50 ms` at `crates/bbnav/src/trunk.rs:36`) still shifts `TeleopVelocity` MCU `rx_us` (`mux.rs:1359`) and precludes exact remaining stick lifetime across MCU warm resets.
  - *Forecloses*: Sub-millisecond exact `200 ms` `TeleopVelocity` staging expiry under CTS stalls and exact pre-reboot stick remaining lifetime (`OPEN-Q-2` Option A).
- **Adopter seam**: `WIRE_PROTOCOL_VERSION` (`crates/bbwire/src/lib.rs:62`) and `HelloFrame` (`crates/bbwire/src/lib.rs:179-184`). Operators/developers who update only one peer under Option A see `rx_schema_mismatches` / `schema_mismatch_count` increment and `LinkHealthState` remain `Connecting`/`Syncing`; if they do nothing, the vehicle refuses companion authority and remains safe in `McuFailsafe` or RC override.

### Decision 2 (`OPEN-Q-2`): Pre-Reboot Remote Stick Lifetime Across MCU Warm Reset
- **Option A (Recommended, requires `OPEN-Q-1` Option A) — Carry relative `source_age_us: u64` (`staged_at_companion_us - source_companion_us`) in `CompanionCommand`:**
  - Replace boot-relative `estimated_mcu_us: u64` in `CompanionCommand` (`crates/bbwire/src/lib.rs:118`) with `source_age_us: u64` (`staged_at_companion_us - source_companion_us`, pure companion monotonic elapsed age at staging). On MCU (`crates/bbcore/src/mux.rs:1355-1465`), `producer_ts = cmd.producer_mcu_us.min(rx_us)` anchors `COMPANION_TIMEOUT_US` (`200_000 us`), while source elapsed age at tick `now_us` is `(now_us - producer_ts).saturating_add(cmd.source_age_us)` (`<= 300_000 us` for `TeleopVelocity`, `<= 200_000 us` for `Autonomous`). A `295 ms`-old stick staged at `10 ms` MCU uptime holds velocity at `15_000 us` (`300_000 us` age) and clamps a single retained frame to `VelocitySetpoint::ZERO` (`deadman_active = true`) at `15_001 us` (`300_001 us` age). Non-teleop pre-boot setpoints (`now_mcu_us.checked_sub(total_source_age_us).is_none()`) remain rejected (`trunk.rs:550-552`).
  - *Cost / blast radius*: Replaces `estimated_mcu_us` with `source_age_us` across `bbwire`, `bbcore::mux`, `bbnav::{trunk,mavlink,soak}`, `bbsim::fault_soak`, and `bbcrsf` test fixtures; deletes the `0`-substitution branch in `trunk.rs:530-542`.
  - *Forecloses*: Wire v2 schema hash `0xa64aee57`.
- **Option B — Conservative companion zero-clamp for pre-boot teleop sticks (`source_age_us > now_mcu_us`):**
  - Whenever `now_mcu_us.checked_sub(source_age_us)` is `None` (`crates/bbnav/src/trunk.rs:528`), immediately encode zero velocity on `TeleopVelocity` (`vx = vy = vz = yaw_rate = 0.0`) until a post-boot stick sample (`source_age_us <= now_mcu_us`) arrives. Compatible with both `OPEN-Q-1` Option A and Option B.
  - *Cost / blast radius*: ~10 LOC in `crates/bbnav/src/trunk.rs:527-542`.
  - *Forecloses*: Preserving non-zero stick motion for up to `300 ms` across a warm MCU reset until the next operator stick packet arrives.
- **Adopter seam**: `CompanionTrunkCore::encode_command_staged` (`crates/bbnav/src/trunk.rs:498-567`) and `CommandMux::update_companion_command` (`crates/bbcore/src/mux.rs:1352-1396`). `CompanionTrunkHandle` callers are unchanged; doing nothing yields exact `300 ms` deadman expiry (Option A) or conservative immediate zero velocity during the first `<= 300 ms` post-reset window (Option B).

## Risks / Trade-offs
- **Coordinated flashing under Wire v3**: Bench and SITL workflows in this monorepo build `bbnav` and `bbpilot` from the same workspace revision; explicit `WIRE_PROTOCOL_VERSION = 3` makes version skew self-diagnosing (`UnsupportedVersion`) rather than silent `SchemaMismatch` under version `2`. All timing evidence remains `modelled` on host and `compile-checked` on both STM32H743 BSPs until hardware UART capture.

## Migration Plan
1. Apply owner rulings on `OPEN-Q-1` and `OPEN-Q-2` across `bbwire`, `bbcore::mux`, `bbnav::{trunk,mavlink,soak}`, and `bbsim::fault_soak`.
2. Add retained-frame pre-reboot stick deadman tests through `CompanionTrunkCore` + `McuTrunkEndpoint` + `CommandMux` and old/new (`v2`/`v3`) vs new/new peer rollout tests.
3. Run `cargo mutants` (`0` missed) and `task verify`, archive this OpenSpec change, update PR #65 description, and request re-review.

## Open Questions
- **`OPEN-Q-1` (Needs Owner Ruling)**: Adopt Option A (coordinated Wire v3 bump `WIRE_PROTOCOL_VERSION = 3` failing closed on mixed v2/v3 peers, updating PR #65 rollout notes) or Option B (revert `CompanionCommand` to Wire v2 `0xa64aee57` for mixed-build interoperability with conservative companion gating)?
- **`OPEN-Q-2` (Needs Owner Ruling)**: Adopt Option A (carry relative `source_age_us: u64` in `CompanionCommand` under Wire v3 so a single retained pre-reboot stick frame expires to zero velocity at exact `300_001 us` stick age) or Option B (conservatively zero-clamp any pre-boot teleop stick sample `source_age_us > now_mcu_us` on the companion)?
