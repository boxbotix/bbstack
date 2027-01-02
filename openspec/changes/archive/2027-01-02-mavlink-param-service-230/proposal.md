# Proposal: Read-Only `0xB1` MAVLink `PARAM_*` List/Read Service (`#20`–`#23`) with `C-Cast` Encoding and Permanent Safety Fence

Track: `design` (adds a `mavlink-edge` Requirement, updates `#148` capability advertising, extends `EdgeStateInput`, and binds `#230` runtime semantics from setup contract § 6)
Addresses: #230
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:139163dce855

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When a ground station discovers capabilities or asks for vehicle parameters before or after the flight controller reports its loaded parameter block:** the companion advertises cast-to-float parameter encoding in its version report, updates its read-only parameter view straight from the flight controller's current-boot snapshot without modifying the trunk safety core or adding a companion parameter store, clears that view across controller reboots and link blackouts, and withholds parameter value replies until a valid current-boot snapshot arrives rather than fabricating defaults.
- **When a ground station requests the full parameter list or a single parameter by name or position:** on trusted loopback and verified signed links (including signed links with clock offset), the companion answers list requests with an immediate full burst and single-parameter reads with one value routed only to the requesting socket without redirecting another socket's telemetry stream, stays silent on unknown names or out-of-range positions, and silently drops parameter requests on untrusted network binds to prevent amplification.
- **When a ground station attempts to write a parameter over the link:** the companion mutates no parameter, vehicle, or manual-control state, keeps write requests subject to existing signed freshness and addressing rules, silently drops untrusted or off-target attempts, echoes the unchanged flight-controller value first only when the name is known and a valid current-boot snapshot is available, and always replies with a fixed read-only warning notice while keeping the nine permanent safety exclusions documented and individually verified in tests.

## Why

`boxbotix/bbops` (`#227` item 1a) needs standard `common.xml` `#20`–`#23` parameter list and single-parameter read over the `0xB1` MAVLink v2 edge backed by the vehicle's actual `BBPM` v2 `ParamBlock` (`#229` Wire v8 `ParamSnapshot`), without inventing a second companion parameter store or opening unexercised Bank 2 Flash writes or safety-critical parameters. `bbnav::trunk` already caches nonce-validated `ParamSnapshot` in `TrunkStateObservation.param_snapshot` and clears it on reboot/blackout, so `#230` requires zero `bbwire`, `bbcore`, `bbsim`, or `trunk.rs` changes. All `#230` verification is `modelled` and `compile-checked`.

## What Changes

- `crates/bbnav/src/mavlink.rs`: add `pub param_snapshot: Option<ParamSnapshot>` to `EdgeStateInput`, cache validated `Loaded` `ParamSnapshotValues` via `poll_outbound` and crate-private `set_param_snapshot` (cleared on `clear_staged_mode`), advertise `MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST` in `#148 AUTOPILOT_VERSION`, project all 35 fixed `<= 16 B` `param_id` entries using `C-cast` `f32` encoding, serve addressed `#21 PARAM_REQUEST_LIST` (35-frame burst) and `#20 PARAM_REQUEST_READ` (by `param_id` or `param_index`, shared resolution predicate for `NetworkSigned` query exemption) on trusted ingress while withholding `#22` pre-snapshot and dropping silently on `UntrustedNetworkTelemetryOnly`, and refuse every admitted, addressed `#23 PARAM_SET` unconditionally with zero state mutation (echoing unchanged `#22` first only if the ID resolves and a valid current-boot `Loaded` value is available, and always following or responding alone with one `#253` `MAV_SEVERITY_WARNING` containing `PARAM: read-only`, omitting any runtime fence flag or warning-format branches while keeping the nine permanent exclusions in contract § 2.2).
- `crates/bbnav/src/{mavlink_udp.rs,sitl.rs,bblink_ipc.rs}`: plumb `obs.param_snapshot` into `EdgeStateInput` across `DirectBench`, `SitlLocal`, and `bblink_ipc`, refresh cached snapshots from atomic `self.cmd.observe_state()` before UDP dispatch, keep `#20`–`#23` replies routed strictly to `Some(src)` without redirecting `last_peer`, remove Slice-1/Slice-2 `#230` `// shortcut:` tags, and preserve `DirectBench`'s pre-`Loaded` gate.
- `docs/architecture/mavlink-0xb1-setup-contract.md` & tests (`crates/bbnav/src/{mavlink.rs,mavlink_udp.rs,bblink_ipc.rs}`, `crates/bbnav/tests/{sitl_udp.rs,trunk_mavlink_udp.rs}`): promote `#230` runtime rules from § 6 provisional to § 3 binding and add reference-model unit, multi-socket UDP routing, live loopback UDP (`LoopbackTrusted`, `NetworkSigned`, `UntrustedNetworkTelemetryOnly`), `DirectBench` reboot, `bblink_ipc`, and scoped `cargo mutants` tests.

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified files: `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/mavlink_udp.rs`, `crates/bbnav/src/sitl.rs`, `crates/bbnav/src/bblink_ipc.rs`, `crates/bbnav/tests/sitl_udp.rs`, `crates/bbnav/tests/trunk_mavlink_udp.rs`, `docs/architecture/mavlink-0xb1-setup-contract.md`, `openspec/specs/mavlink-edge/spec.md` (at archive).
- Planned gate files touched by `tasks.md`: `none`.
