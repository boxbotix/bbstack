# Proposal: `0xB1` Preflight Readiness via `SYS_STATUS` `PREARM_CHECK`, `STATUSTEXT` Reasons, and `MAV_CMD_RUN_PREARM_CHECKS (401)`

Track: `design` (adds a `mavlink-edge` Requirement and binds `#231` runtime semantics from setup contract § 6)
Addresses: #231
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the vehicle reports preflight health before parameters arrive, during a link blackout, or with unrecognized blocker flags:** the companion reuses the current-boot parameter snapshot and live telemetry already on the edge without adding public input fields or touching the trunk safety core, short-circuits stale or offline links to report only that the trunk is offline instead of false sensor or radio alarms, treats a low physical arm switch on a healthy radio link as ready only after the snapshot confirms radio-required mode, and fails closed whenever the radio policy is unknown or an unrecognized blocker bit appears.
- **When disarmed preflight blockers appear or clear over time:** the companion stays silent on its initial baseline, immediately warns on each newly active blocker and notices once all blockers clear, and limits repeated warnings for the same oscillating blocker to once per second so boundary chatter never floods logs or slow radio links while keeping status bits and manual checks instant.
- **When a ground station runs an on-demand preflight check over local, signed, untrusted, or pre-loaded bench links:** trusted links (including signed links with clock offset) return a temporary rejection while armed and an accepted reply followed by the live blocker or ready lines while disarmed without changing any staged vehicle command, untrusted links remain denied, direct bench links answer read-only preflight checks even before parameters finish loading so operators can diagnose offline trunks or corrupt flash, and remote arming stays denied.

## Why

`boxbotix/bbops` (`#227` item 2) needs structured preflight readiness (`ready` vs `why not`) driven by the vehicle's actual Wire v8 `McuTelemetry.arm_blockers` (`#229`) and companion trunk/link health, including on-demand re-emission for late-connecting ground stations. `bbwire`, `bbcore`, `bbsim`, and `bbnav::trunk` already compute and transport `arm_blockers` and `ParamSnapshot`, so `#231` lives strictly inside `crates/bbnav`. All `#231` verification is `modelled` and `compile-checked`.

## What Changes

- `crates/bbnav/src/mavlink.rs`: populate `#1 SYS_STATUS` `sensors_present`/`enabled`/`health` (`3D_GYRO`, `3D_ACCEL`, `RC_RECEIVER`, `PREARM_CHECK`), emit `<= 50 B` `#253 STATUSTEXT` lines on disarmed blocker transitions with a per-condition `1 s` re-emission cooldown, implement `MAV_CMD_RUN_PREARM_CHECKS (401)` (query-exempt on `NetworkSigned`, `DENIED` on untrusted, `TEMPORARILY_REJECTED` when armed, `ACCEPTED` + live reasons/ready notice when disarmed), add crate-private `refresh_preflight_state`, and preserve `MAV_CMD_COMPONENT_ARM_DISARM (400)` `DENIED`.
- `crates/bbnav/src/{mavlink_udp.rs,sitl.rs,bblink_ipc.rs}`: gate `mcu_build_id` on `state != Stale`, refresh preflight state from live `observe_state()` before UDP dispatch, and allow read-only `401` pre-`Loaded` on `DirectBench` with zero edits to `trunk.rs`, `bbwire`, `bbcore`, or `bbsim`.
- `docs/architecture/mavlink-0xb1-setup-contract.md` & tests: promote `#231` runtime rules from § 6 provisional to § 5 binding and add independent-oracle unit, live loopback UDP `bbnav sitl` multi-domain, `DirectBench`, `bblink_ipc`, and scoped `cargo mutants` tests.

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified files: `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/mavlink_udp.rs`, `crates/bbnav/src/sitl.rs`, `crates/bbnav/src/bblink_ipc.rs`, `crates/bbnav/tests/sitl_udp.rs`, `crates/bbnav/tests/trunk_mavlink_udp.rs`, `docs/architecture/mavlink-0xb1-setup-contract.md`, `openspec/specs/mavlink-edge/spec.md` (at archive).
- Planned gate files touched by `tasks.md`: `none`.
