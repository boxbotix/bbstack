# Design: `0xB1` Waypoint Mission Wire Contract and Sans-I/O `MISSION_*` Codecs (Slice 1)

## Context

Inventory opened this session (`origin/main` at `0270b7b`; owner 7-point contract & Slice-1/Slice-2 split on `#223` `issuecomment-8192107244`, paired with `#224` and `boxbotix/bbops#165`; Tier-1 MIT `mavlink/mavlink` `message_definitions/v1.0/common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`):

- `crates/bbnav/src/mavlink.rs:97-148`: closed 9-message `0xB1` allowlist (`#0`, `#1`, `#31`, `#32`, `#33`, `#76`, `#77`, `#84`, `#253`), `MAV_FRAME_{LOCAL,BODY}_NED`, `MAV_CMD_{NAV_LOITER_UNLIM,DO_SET_MODE,COMPONENT_ARM_DISARM,USER_1}`, and `CRC_EXTRA_*` constants.
- `crates/bbnav/src/mavlink.rs:654-680,896-901,948-960`: `MavlinkMessage` enum, `MavlinkError::UnsupportedMessageId`, and `message_spec(msg_id) -> Option<(u8, usize)>`.
- `crates/bbnav/src/mavlink.rs:988-1127,1196-1356`: `encode_frame_with` and `decode_padded_payload` use fixed `[0u8; 64]` scratch buffers; every integer `MISSION_*` message (`<= 38 B` for `#73 MISSION_ITEM_INT`) fits without changing buffer size or `MavlinkStreamParser` (`1375-1467`).
- `crates/bbnav/src/mavlink.rs:2747-2930`: `MavlinkEdgeAdapter::exempt_from_start_clock_bound`, `evaluate_trusted`, and `translate_command_long` currently answer unknown `MAV_CMD` IDs with `MAV_RESULT_UNSUPPORTED` (or `MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly`) and drop non-command messages with `InboundOutcome::none()`.
- `crates/bbnav/src/mavlink.rs:3821-3827`: existing unit test rejects `#44` and `#73` alongside `#70`, `#20..#23`, `#39`, `#11_000`; `#39`, `#40`, `#41`, `#70`, `#20..#23`, `#11_000` remain rejected in Slice 1.
- `crates/bbnav/src/lib.rs:33-47`: re-exports public `mavlink` types and constants; no external match on `MavlinkMessage` in `mavlink_udp.rs`, `sitl.rs`, or `bblink_ipc.rs` is exhaustive, and `tools/check_boundary.sh:6-7` plus `crates/bbnav/Cargo.toml:9-26` confirm zero MAVLink dependencies outside `bbnav`.
- `openspec/specs/mavlink-edge/spec.md:1-32` & `THIRD_PARTY_NOTICES:76-82`: document the 9-message `0xB1` contract pinned to `mavlink/mavlink` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`.

## Goals / Non-Goals

- **Goals:** Publish `docs/architecture/mavlink-0xb1-mission-contract.md` and `openspec/specs/mavlink-edge/spec.md` requirements pinning all 7 owner-approved contract points (`#223` `issuecomment-8192107244`); implement pure, panic-free, sans-I/O `common.xml` integer `MISSION_*` wire codecs, constants, and golden/fuzz-resync tests in `crates/bbnav/src/mavlink.rs` with a fail-closed Slice-1 adapter stub; unblock `boxbotix/bbops#165` on merge.
- **Non-Goals:** Implementing the mission store, transfer state machine, 2D Pure Pursuit follower, or `bbnav sitl` mission execution (all `#224`); adding MAVLink code to `bbcore`, `bbwire`, `bbcrsf`, or `firmware/bbpilot`; adding Cargo dependencies; supporting float `#39`/`#40`, `#41 MISSION_SET_CURRENT`, `FENCE`, `RALLY`, `Quadcopter`, or legged missions.

## Decisions

### Decision 1: Include `#43 MISSION_REQUEST_LIST` for standard `common.xml` mission download initiation
- **Option A (Recommended):** Include `#43 MISSION_REQUEST_LIST` (`CRC_EXTRA = 132`, `2 B` base / `3 B` full with v2 `mission_type`) alongside the 7 mission messages listed in `issuecomment-8192107244` (`#42`, `#44`, `#45`, `#46`, `#47`, `#51`, `#73`), making 8 mission messages (`17` total in `bbnav::mavlink`). Standard MAVLink download (`GCS -> #43 MISSION_REQUEST_LIST -> Vehicle #44 MISSION_COUNT -> GCS #51 MISSION_REQUEST_INT -> Vehicle #73 MISSION_ITEM_INT -> GCS #47 MISSION_ACK`) works verbatim for `bbops` and `#224`.
  - *Cost / Blast radius:* Minimal (`~20` lines in `mavlink.rs`, identical `3 B` shape to `#45 MISSION_CLEAR_ALL`). *Forecloses:* Non-standard download workarounds. *Adopter seam:* `bbops` uses standard `common.xml` download initiation; if `#43` is omitted, `bbops` cannot request `MISSION_COUNT` on demand.
- **Option B:** Keep strictly the 7 named messages (`16` total) without `#43`; `bbops` must infer `total` from periodic `#42 MISSION_CURRENT` and issue `#51 MISSION_REQUEST_INT` directly.
  - *Cost / Blast radius:* Forces non-standard download flow in both `bbops#165` and `#224` and fails to request count before first `MISSION_CURRENT`.

### Decision 2: Fail-closed `MavlinkEdgeAdapter` runtime stub in Slice 1 (`#223`)
- **Option A (Recommended):** Decode and validate all mission messages at the wire codec (`encode_frame`, `decode_frame`, `decode_received`, `MavlinkStreamParser`), while `MavlinkEdgeAdapter` drops inbound `MISSION_*` frames with `InboundOutcome::none()` (tagged `// shortcut: ... upgrade in #224`) and leaves `MAV_CMD_MISSION_START (300)`, `MAV_CMD_DO_PAUSE_CONTINUE (193)`, and `MAV_CMD_DO_SET_MISSION_CURRENT (224)` answering `MAV_RESULT_UNSUPPORTED` on trusted ingress (`MAV_RESULT_DENIED` on `UntrustedNetworkTelemetryOnly`) with zero `CompanionMode` mutation or `NetworkSigned` clock-bound exemption changes until `#224` lands the mission store and pause handler.
  - *Cost / Blast radius:* Minimal (`crates/bbnav/src/mavlink.rs` only; zero runtime behavioral change to `sitl.rs`, `mavlink_udp.rs`, `bblink_ipc.rs`, or safety paths). *Forecloses:* Returning premature `MISSION_ACK` frames before transfer state exists. *Adopter seam:* Existing `bbnav` callers require zero changes; `#224` replaces the single `// shortcut:` match arm.
- **Option B:** Reply `MISSION_ACK(MAV_MISSION_UNSUPPORTED)` to addressed inbound `MISSION_*` frames on trusted ingress in Slice 1.
  - *Cost / Blast radius:* Adds throwaway reply logic replaced immediately in `#224` and emits unsolicited mission acks before upload/download state machines exist.

### Decision 3: Normative cross-repo contract document pinning byte layouts, validation bounds, and safety-path outcomes
- **Option A (Recommended):** Commit `docs/architecture/mavlink-0xb1-mission-contract.md` pinned to `mavlink/mavlink` `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` specifying exact wire field offsets, `CRC_EXTRA`, `MISSION_STATE`, per-field validation and `MAV_MISSION_RESULT` codes (`count == 0 -> INVALID`, `count > 128 -> NO_SPACE`, `mission_type != 0 -> UNSUPPORTED`, `command != 16 -> UNSUPPORTED`, `frame not in {5,6} -> UNSUPPORTED_FRAME`, `x` outside `[-90e7, 90e7] -> INVALID_PARAM5_X`, `y` outside `[-180e7, 180e7] -> INVALID_PARAM6_Y`, non-finite `z -> INVALID_PARAM7`, `param1 != 0.0` or non-finite `-> INVALID_PARAM1`, `param2` not `0.0` and outside `[0.5, 50.0] -> INVALID_PARAM2`, `param3 != 0.0` or non-finite `-> INVALID_PARAM3`, `param4` infinite `-> INVALID_PARAM4` while `NaN` or finite allowed per `common.xml`, `autocontinue != 1 -> INVALID`), single-shot `COMMAND_LONG` preconditions (`300`/`193`/`224`), lost-link continuation to `HoldPosition`, and authority-takeover `Running -> Paused` (`HoldPosition`, no auto-resume; disarm -> `Idle`), mirrored in `openspec/specs/mavlink-edge/spec.md`.
  - *Cost / Blast radius:* Docs + spec only; eliminates `bbops#150`-style drift between `bbops#165` and `#224`. *Forecloses:* Ad-hoc parameter validation divergence across repos. *Adopter seam:* `bbops#165` pins directly to the merged `main` commit SHA and `docs/architecture/mavlink-0xb1-mission-contract.md`.
- **Option B:** Leave field-level validation edge cases (such as `param1`/`param3`/`param4 = NaN`/`autocontinue`) unspecified in Slice 1 and settle them during `#224`.
  - *Cost / Blast radius:* High drift risk for `bbops#165` `internal/mocksitl` running in parallel with `#224`.

## Risks / Trade-offs

- **Cross-repo pin accuracy:** Any mismatch in `CRC_EXTRA` or field byte offsets between `common.xml`, the contract doc, and `mavlink.rs` would break `bbops` interop; mitigated by computing every `CRC_EXTRA` and golden vector directly from pinned `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` and checking against an independent bitwise X.25 CRC oracle.
- **No runtime mission execution in Slice 1:** Inbound `MISSION_*` frames remain fail-closed (`InboundOutcome::none()`) until `#224` lands; clearly scoped in contract and spec so callers cannot mistake Slice 1 for live execution.
- **Zero gate files:** `Taskfile.yml`, `.github/workflows/`, `.agents/review-policy.json`, and `.agents/hosts/` are untouched.

## Migration Plan

1. Resolve `OPEN-Q-1` and obtain proposal approval (`Approved-by:` / `Judged-by:`) on this digest, clearing Task `1.1`.
2. Implement Tasks `2.1`–`5.1` (`docs/architecture/mavlink-0xb1-mission-contract.md`, `openspec/specs/mavlink-edge/spec.md`, `THIRD_PARTY_NOTICES`, `crates/bbnav/src/{mavlink.rs,lib.rs}`, independent-oracle golden/fuzz-resync tests, `cargo mutants`, disposable `/tmp` archive dry-run, `task verify`, `cargo clean`), pass CI + cross-provider review, archive in one docs-only commit, and post merged `main` SHA + contract path on `boxbotix/bbops#165`. Rollback: `git revert`.

## Open Questions

- **OPEN-Q-1 (needs owner/judge ruling):** Should Slice 1 include `#43 MISSION_REQUEST_LIST` (`common.xml`, `CRC_EXTRA = 132`, `3 B`) alongside the 7 mission messages listed in `#223` `issuecomment-8192107244` so mission download follows standard `common.xml` (`MISSION_REQUEST_LIST -> MISSION_COUNT -> MISSION_REQUEST_INT -> MISSION_ITEM_INT -> MISSION_ACK`)? **Recommended:** Yes (Decision 1 Option A).
  *(All 7 contract items in `#223` `issuecomment-8192107244` are already owner-approved; resolving `OPEN-Q-1` and approving this digest clears Task `1.1`.)*
