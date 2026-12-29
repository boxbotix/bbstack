# Design: `0xB1` Waypoint Mission Wire Contract and Sans-I/O `MISSION_*` Codecs (Slice 1)

## Context

Inventory opened this session (`origin/main` at `0270b7b`; owner 7-point contract & Slice-1/Slice-2 split on `#223` `issuecomment-8192107244`, design judge ruling `issuecomment-8192395066`, paired with `#224` and `boxbotix/bbops#165`; Tier-1 MIT `mavlink/mavlink` `message_definitions/v1.0/common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`):

- `crates/bbnav/src/mavlink.rs:97-148`: closed 9-message `0xB1` allowlist (`#0`, `#1`, `#31`, `#32`, `#33`, `#76`, `#77`, `#84`, `#253`), `MAV_FRAME_{LOCAL,BODY}_NED`, `MAV_CMD_{NAV_LOITER_UNLIM,DO_SET_MODE,COMPONENT_ARM_DISARM,USER_1}`, and `CRC_EXTRA_*` constants.
- `crates/bbnav/src/mavlink.rs:654-680,896-901,948-960`: `MavlinkMessage` enum, `MavlinkError::UnsupportedMessageId`, and `message_spec(msg_id) -> Option<(u8, usize)>`.
- `crates/bbnav/src/mavlink.rs:988-1127,1196-1356`: `encode_frame_with` and `decode_padded_payload` use fixed `[0u8; 64]` scratch buffers; every integer `MISSION_*` message (`<= 38 B` for `#73 MISSION_ITEM_INT`) fits without changing buffer size or `MavlinkStreamParser` (`1375-1467`).
- `crates/bbnav/src/mavlink.rs:2650-2930`: `handle_inbound_frame`, `deny_if_addressed`, `handle_inbound_received`, `exempt_from_start_clock_bound`, `evaluate_trusted`, and `translate_command_long` already answer addressed unknown `MAV_CMD`s with `MAV_RESULT_UNSUPPORTED` on admitted trusted traffic and `MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly`, keep failed signed admission and off-target commands silent (`InboundOutcome::none()`), ignore non-command messages in `evaluate_trusted`'s existing ignored-message arm, and expire teleop deadman at `> 300_000 us`.
- `crates/bbnav/src/mavlink.rs:3821-3827`: existing unit test rejects `#44` and `#73` alongside `#70`, `#20..#23`, `#39`, `#11_000`; `#39`, `#40`, `#41`, `#70`, `#20..#23`, `#11_000` remain rejected in Slice 1.
- `crates/bbnav/src/lib.rs:33-47`: re-exports public `mavlink` types and constants; no external match on `MavlinkMessage` in `mavlink_udp.rs`, `sitl.rs`, or `bblink_ipc.rs` is exhaustive, and `tools/check_boundary.sh:6-7` plus `crates/bbnav/Cargo.toml:9-26` confirm zero MAVLink dependencies outside `bbnav`.
- `openspec/specs/mavlink-edge/spec.md:1-32` & `THIRD_PARTY_NOTICES:76-82`: document the 9-message `0xB1` contract pinned to `mavlink/mavlink` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`.

## Goals / Non-Goals

- **Goals:** Publish `docs/architecture/mavlink-0xb1-mission-contract.md` as the single normative cross-repo contract covering all 7 owner-approved points (`#223` `issuecomment-8192107244`) and `#43` download initiation; reference it from `openspec/specs/mavlink-edge/spec.md`; implement pure, panic-free, sans-I/O `common.xml` codecs and golden/fuzz-resync/ingress tests in `crates/bbnav/src/mavlink.rs`; unblock `boxbotix/bbops#165` on merge.
- **Non-Goals:** Implementing the mission store, transfer state machine, 2D Pure Pursuit follower, or `bbnav sitl` mission execution (all `#224`); adding MAVLink code outside `bbnav`; adding Cargo dependencies; provisional `MISSION_ACK` replies, dedicated command handlers, or new pause clock-bound exemptions in `#223`; supporting float `#39`/`#40`, `#41 MISSION_SET_CURRENT`, `FENCE`, `RALLY`, `Quadcopter`, or legged missions.

## Decisions

### Decision 1: Include `#43 MISSION_REQUEST_LIST` for standard `common.xml` mission download initiation
- **Option A (Selected — per design judge `issuecomment-8192395066`):** Include `#43 MISSION_REQUEST_LIST` (`CRC_EXTRA = 132`, two target bytes `target_system`/`target_component` plus v2 `mission_type` extension, `2 B` base / `3 B` full) alongside the 7 mission messages in `issuecomment-8192107244` (`#42`, `#44`, `#45`, `#46`, `#47`, `#51`, `#73`), making 8 mission messages (`17` total in `bbnav::mavlink`). Cover both trimmed `mission_type = 0` (`2 B` payload) and a populated non-zero `mission_type` extension (`3 B` payload), with no new dependency, polling fallback, or transfer state in Slice 1.
  - *Cost / Blast radius:* Minimal (`~20` lines in `mavlink.rs`, identical `3 B` shape to `#45 MISSION_CLEAR_ALL`). *Forecloses:* Non-standard download workarounds or waiting on optional `#42.total`. *Adopter seam:* A newly connected `bbops` GCS requests `#44 MISSION_COUNT` immediately via `#43`; if `#43` were omitted, download initiation would stall when `#42.total == 0` (unsupported).
- **Option B:** Keep strictly the 7 named messages (`16` total) without `#43` and infer `total` from periodic `#42 MISSION_CURRENT`.
  - *Cost / Blast radius:* Non-standard download flow in `bbops#165` and `#224`; fails when `#42.total` is absent or before first `MISSION_CURRENT`.

### Decision 2: Ignore decoded `MISSION_*` variants in `evaluate_trusted` and leave dispatch/ingress unchanged in Slice 1 (`#223`)
- **Option A (Selected — per design judge `issuecomment-8192395066`):** Add the eight variants to the existing ignored-message arm in `evaluate_trusted`, marking the `#224` deferral (`// shortcut:`). Leave command dispatch and ingress checks unchanged. Existing paths already answer addressed `300`/`193`/`224` with `MAV_RESULT_UNSUPPORTED` on admitted trusted traffic and `MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly`, keep failed signed admission and off-target commands silent, produce zero mission-induced `CompanionMode` changes, and preserve normal teleop deadman expiry. No provisional `MISSION_ACK`, dedicated command handlers, or new pause exemption in `#223`.
  - *Cost / Blast radius:* Minimal (`crates/bbnav/src/mavlink.rs` only; zero change to `sitl.rs`, `mavlink_udp.rs`, `bblink_ipc.rs`, or safety paths). *Forecloses:* Throwaway Slice-1 ack/handler code before `#224` transfer state exists. *Adopter seam:* Existing `bbnav` callers require zero changes; `#224` replaces only the marked `evaluate_trusted` deferral and command arms.
- **Option B:** Add a separate Slice-1 runtime stub emitting provisional `MISSION_ACK(MAV_MISSION_UNSUPPORTED)` or dedicated `300`/`193`/`224` handlers.
  - *Cost / Blast radius:* Extra throwaway mechanism immediately rewritten in `#224`.

### Decision 3: Single normative cross-repo contract document referenced by OpenSpec
- **Option A (Selected — per design judge `issuecomment-8192395066`):** Pin layouts, field validation, rejection codes, retry and staging-cancellation rules, command preconditions and physical outcomes once in `docs/architecture/mavlink-0xb1-mission-contract.md` (pinned to `mavlink/mavlink` `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`). Require conformance in the OpenSpec scenarios and reference the tables there rather than duplicating validation tables. In that contract: distinguish zero-count upload (`MAV_MISSION_INVALID`), empty-store download (`#44` `count = 0`, no item requests), and empty-store `#42.total = 65535 (UINT16_MAX)`; cancel staging on accepted Start/Continue/Clear and make duplicate/lost-ACK retries idempotent; separate live `P2` teleop takeover from release-to-`HoldPosition` fallback; align `224` (`Completed -> Paused`, `MAV_RESULT_FAILED` on empty/out-of-range seq) and `param4 = NaN` with `common.xml`; and identify profile-specific rules separately from XML definitions and the owner's seven points (`#224` implements these behaviors; `bbops#165` pins the same contract).
  - *Cost / Blast radius:* Docs + concise spec references only; prevents `bbops#150`-style cross-repo drift and intra-repo table duplication. *Forecloses:* Divergent validation rules across `spec.md`, `design.md`, `#224`, and `bbops#165`. *Adopter seam:* `bbops#165` and `#224` implement directly against one pinned contract document.
- **Option B:** Duplicate full field validation tables across `design.md`, `spec.md`, and the contract doc, or leave validation edge cases to `#224`.
  - *Cost / Blast radius:* Drift between duplicated tables or parallel drift with `bbops#165`.

## Risks / Trade-offs

- **Wire parity accuracy:** Any `CRC_EXTRA` or offset error would break `bbops` interop; mitigated by computing every constant and golden fixture directly from pinned `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` and verifying against an independent bitwise X.25 CRC oracle (`#224` adds live download/execution coverage).
- **No runtime mission execution in Slice 1:** Decoded `MISSION_*` frames remain ignored in `evaluate_trusted` until `#224` lands.
- **Zero gate files:** `Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, and `.agents/hosts/` are untouched.

## Migration Plan

1. Obtain formal proposal approval (`Approved-by:` / `Judged-by:`) on this refreshed digest and clear Task `1.1`.
2. Implement Tasks `2.1`–`5.1` (`docs/architecture/mavlink-0xb1-mission-contract.md`, `openspec/specs/mavlink-edge/spec.md`, `THIRD_PARTY_NOTICES`, `crates/bbnav/src/{mavlink.rs,lib.rs}`, independent-oracle golden/fuzz-resync/ingress/deadman tests, `cargo mutants`, disposable `/tmp` archive dry-run, `task verify`, `cargo clean`), pass CI + cross-provider review, archive in one docs-only commit, and post merged `main` SHA + contract path on `boxbotix/bbops#165`. Rollback: `git revert`.

## Open Questions

All design questions (`OPEN-Q-1` and Decisions 1–3) are resolved per design judge ruling `issuecomment-8192395066` (Decision 1A: include `#43 MISSION_REQUEST_LIST`; Decision 2A: add the eight variants to `evaluate_trusted`'s existing ignored-message arm and leave command dispatch and ingress checks unchanged; Decision 3A: single normative source in `docs/architecture/mavlink-0xb1-mission-contract.md` referenced from OpenSpec). Only formal proposal approval on this refreshed digest remains before clearing Task `1.1`.
