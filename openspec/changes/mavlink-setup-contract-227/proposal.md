# Proposal: `0xB1` Vehicle Setup Wire Contract and Sans-I/O `PARAM_*` / `AUTOPILOT_VERSION` Codecs (Slice 1)

Track: `design` (adds `mavlink-edge` Requirements and publishes the single normative cross-repo vehicle setup, read-only parameter fence, and preflight readiness wire contract for `#227` / `#228`–`#231` / `boxbotix/bbops#202`)
Addresses: #227
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the ground station and follow-up vehicle slices build against the vehicle setup contract:** the first slice binds only the wire message layouts, checksum constants, capability and parameter enums, the permanent read-only parameter safety fence, and the owner's six-item roadmap decisions, while keeping follow-up runtime behaviour rules provisional until each follow-up slice's approved design and executable tests land.
- **When the companion encodes or decodes full version-discovery messages containing extended unique identifiers:** the codec expands its fixed stack payload buffer to fit the larger message without heap allocation and keeps streaming parser bounds unchanged.
- **Before version discovery, parameter serving, and preflight readiness land in the follow-up slices:** the companion encodes and decodes all five new setup messages cleanly, ignores them in its existing ignored-message path, and leaves command handling and ingress trust checks unchanged so inbound setup traffic causes no runtime behaviour or vehicle motion change.

## Why

The owner approved the M2.6 slice sequence (`#227 -> #228 -> #229 -> #230 -> #231`), the 6-item `bbops` vehicle-services roadmap, and the permanent read-only parameter safety fence on `#227` (`issuecomment-8289930120`) so Slice 1 (`#227`) commits the normative setup wire contract and sans-I/O `common.xml` / `standard.xml` codecs to unblock `boxbotix/bbops#202` immediately, while `#228`–`#231` implement runtime version reporting, Wire v8 MCU snapshots/blockers, read-only parameter serving, and preflight readiness. All Slice-1 verification is `modelled` and `compile-checked`.

## What Changes

- `docs/architecture/mavlink-0xb1-setup-contract.md`: binding Slice-1 wire tables, `CRC_EXTRA`, and constants (`common.xml` / `standard.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`), permanent read-only parameter safety fence, verbatim 6-item owner roadmap (`#227` `issuecomment-8289930120`), and `#64` row adoption record (`N6`, `N7` implemented subset, `C10` read-only, pre-arm readiness), with `#228`–`#231` runtime rules marked provisional.
- `openspec/specs/mavlink-edge/spec.md` & `THIRD_PARTY_NOTICES`: preserve every base sentence in `openspec/specs/mavlink-edge/spec.md:4,8-13` verbatim with only the minimal allowlist/exclusion token edits (expanding from `17` to `22` messages), add the binding Slice-1 contract/codec requirements, and update `THIRD_PARTY_NOTICES`.
- `crates/bbnav/src/{mavlink.rs,lib.rs}`: raise codec stack scratch buffers from `64` to `78` bytes (`#148` full v2 payload), add pure, panic-free, sans-I/O codecs, `CRC_EXTRA`, and constants for `#20`–`#23` and `#148`, add the 5 variants to `evaluate_trusted`'s existing ignored-message arm (`// shortcut:` deferred to `#228`/`#230`/`#231`), and add independent bitwise X.25 CRC golden, extension-trimming, chunked stream-resync, and unchanged-ingress tests.

## Capabilities

- Modified capabilities: `mavlink-edge`.

## Impact

- Modified/added files: `docs/architecture/mavlink-0xb1-setup-contract.md`, `THIRD_PARTY_NOTICES`, `openspec/specs/mavlink-edge/spec.md`, `crates/bbnav/src/mavlink.rs`, `crates/bbnav/src/lib.rs`.
- Planned gate files touched by `tasks.md`: `none`.
