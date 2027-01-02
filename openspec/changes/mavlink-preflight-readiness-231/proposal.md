# Proposal: `0xB1` Preflight Readiness via `SYS_STATUS` `PREARM_CHECK`, `STATUSTEXT` Reasons, and `MAV_CMD_RUN_PREARM_CHECKS (401)`

Track: `design` (adds a `mavlink-edge` Requirement, adds one § 5.2 pre-snapshot policy-pending amendment to `docs/architecture/mavlink-0xb1-setup-contract.md`, and binds `#231` runtime semantics from § 6)
Addresses: #231
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:40f212bf6d61

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the vehicle evaluates preflight health before parameters arrive, during a link blackout, while armed, or with unrecognized blocker bits:** the companion reuses existing edge inputs without changing firmware identity or touching the trunk safety core, judges trunk liveness directly from observed trunk health and telemetry age, treats unrecognized blocker bits through the same offline-or-invalid telemetry path without adding a separate blocker slot, keeps armed pre-arm health healthy even during a blackout, keeps the observed radio receiver health bit bound to radio link health separately from controller link-loss blocking, and amends the setup contract to withhold readiness with an explicit pending-policy warning when a low arm switch arrives before the current-boot parameter snapshot resolves the radio policy (reserving the arm-switch veto strictly for confirmed radio-optional vehicles).
- **When disarmed preflight blockers appear, flicker, or clear over time:** the companion stays silent on its initial baseline, tracks the last announced disarmed blocker set, coalesces rapid changes for up to one second after a transition burst, and on the first eligible poll compares the live set against the announced set to emit any newly active blockers in order or readiness on clearance and advance the announced set—preserving every final transition and recovery while keeping status bits immediate and manual checks unthrottled.
- **When a ground station runs an on-demand preflight check over local, signed, untrusted, or pre-loaded bench links:** the companion reuses the same atomic observation and readiness check as periodic output, keeps firmware identity separate from link freshness, returns a temporary rejection while armed and an accepted reply plus requester-only blocker or ready lines while disarmed on trusted links (including signed links with clock offset) with zero command mutation, denies untrusted links, allows read-only preflight diagnostics on direct bench links even before parameters finish loading, and keeps remote arming denied.

## Why

`boxbotix/bbops` (`#227` item 2) needs structured preflight readiness (`ready` vs `why not`) driven by Wire v8 `McuTelemetry.arm_blockers` (`#229`) and companion trunk/link health, including on-demand re-emission for late-connecting ground stations. `bbwire`, `bbcore`, `bbsim`, and `bbnav::trunk` already compute and transport `arm_blockers` and `ParamSnapshot`, so `#231` lives strictly inside `crates/bbnav` (`mavlink.rs` and `mavlink_udp.rs`). All `#231` verification is `modelled` and `compile-checked`.

## What Changes

- `crates/bbnav/src/mavlink.rs`: evaluate preflight readiness in one shared helper from observed trunk health, telemetry age, `has_valid_arm_blockers()`, `ImuTelemetry`, `ParamSnapshot`, and `arm_blockers` (keeping armed `PREARM_CHECK = 1` even during blackout, `RC_RECEIVER` health bound to `crsf_link_healthy`, and pre-snapshot bit 6 reporting `PREARM: RC policy pending`); populate `#1 SYS_STATUS` `sensors_present`/`enabled`/`health`; coalesce disarmed `#253 STATUSTEXT` transitions for up to `1 s` against `last_announced_disarmed`; implement `MAV_CMD_RUN_PREARM_CHECKS (401)` (query-exempt on `NetworkSigned`, `DENIED` on untrusted, `TEMPORARILY_REJECTED` when armed, `ACCEPTED` + live reasons/ready notice when disarmed); add crate-private `refresh_preflight_state`; keep `400` `DENIED`.
- `crates/bbnav/src/mavlink_udp.rs`: keep `mcu_build_id` untouched for `#148` § 4.1, refresh preflight state from the existing atomic `observe_state()` before UDP dispatch in `DirectBench` and `Sitl`, and allow read-only `401` pre-`Loaded` on `DirectBench` with zero edits to `sitl.rs`, `bblink_ipc.rs`, `trunk.rs`, `bbwire`, `bbcore`, or `bbsim`.
- `docs/architecture/mavlink-0xb1-setup-contract.md` & tests: add the § 5.2 `PREARM: RC policy pending` (`25 B`) amendment, promote `#231` runtime rules from § 6 provisional to § 5 binding, and add independent-oracle unit (including coalescing reactivation and recovery sequences), live loopback UDP multi-domain `bbnav sitl`, `DirectBench`, and scoped `cargo mutants` tests.

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified files: `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/mavlink_udp.rs`, `crates/bbnav/tests/sitl_udp.rs`, `crates/bbnav/tests/trunk_mavlink_udp.rs`, `docs/architecture/mavlink-0xb1-setup-contract.md`, `openspec/specs/mavlink-edge/spec.md` (at archive).
- Planned gate files touched by `tasks.md`: `none`.
