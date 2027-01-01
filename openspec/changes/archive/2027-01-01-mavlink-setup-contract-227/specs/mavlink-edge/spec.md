## ADDED Requirements

### Requirement: 0xB1 vehicle setup, parameter, and preflight wire contract
`docs/architecture/mavlink-0xb1-setup-contract.md` SHALL bind pinned XML layouts/CRCs/constants (`#20`–`#23`, `#148`), owner roadmap and 9-parameter fence (`#227` `issuecomment-8289930120`), fixed `param_id` (`<= 16 B`) `ParamBlock` `C-cast` `f32` projection, `#148` field/capability mapping, `PREARM_CHECK`/`401`/`<= 50 B` `STATUSTEXT` blocker table, and `#64` record (`N6` `#148`/512 only, `C10` read-only, pre-arm; `N7` overlap non-adopted); only open runtime details stay provisional.

#### Scenario: Binding setup wire tables, projections, owner roadmap, and #64 record with open runtime details provisional
- **WHEN** `docs/architecture/mavlink-0xb1-setup-contract.md` is audited against pinned `common.xml`/`standard.xml`, `#227` `issuecomment-8289930120`, `bbcore` `ParamBlock`/`DomainGains`/`CommandMux` fields, and `docs/architecture/ras-a-iop-v1.2-assessment.md`
- **THEN** it binds wire layouts, `CRC_EXTRA`, and constants for `#20`–`#23`, `#148`, `512`, `401`, `MAV_SYS_STATUS_PREARM_CHECK`, `MAV_PARAM_TYPE_*`, and `MAV_PROTOCOL_CAPABILITY_*`, plus the owner roadmap, permanent 9-parameter fence, and `#64` record (`N6` `#148` via `512` only, `C10` read-only, pre-arm readiness; `N7` overlap documented without claiming adoption)
- **AND** it binds the fixed `param_id` (`<= 16 B`) to `ParamBlock` field/type/`C-cast` `f32` projection, the `#148` field and implemented-capability mapping, and the `SYS_STATUS` `PREARM_CHECK` / `401` / `<= 50 B` `STATUSTEXT` blocker table, marking only additional runtime details left open by owner decisions provisional while `#228`–`#231` implement and test the services

### Requirement: Sans-I/O PARAM_* and AUTOPILOT_VERSION wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O codecs, `CRC_EXTRA`, and constants (`#20`–`#23`, `#148` up to `78 B` with `uid2`, `512`, `401`, `MAV_SYS_STATUS_PREARM_CHECK`, `MAV_PARAM_TYPE_*`, `MAV_PROTOCOL_CAPABILITY_*`, `MAV_RESULT_TEMPORARILY_REJECTED`) matching `docs/architecture/mavlink-0xb1-setup-contract.md`. In Slice 1 (`#227`), `MavlinkEdgeAdapter` SHALL ignore the five variants in `evaluate_trusted` (`// shortcut:`) with unchanged dispatch and ingress.

#### Scenario: Golden PARAM_* and AUTOPILOT_VERSION codecs, #148 uid2 trimming, chunked stream-resync, and unchanged Slice-1 dispatch
- **WHEN** all 5 setup messages (including `#148` zeroed `uid2` trimmed `<= 60 B`, populated `78 B` `uid2`, and full/NUL-padded `param_id`) are coded against pinned XML fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#37`–`#41`/`#70`/`#110`/`#256`/`#300` in `MavlinkStreamParser`
- **AND** decoded setup frames and addressed/off-target `512`/`401` `COMMAND_LONG`s hit `MavlinkEdgeAdapter` across `LoopbackTrusted`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (admitted and failed admission) during active teleop
- **THEN** all 5 messages match the wire tables and `CRC_EXTRA` (`214`, `159`, `220`, `168`, `178`), excluded IDs fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** `MavlinkEdgeAdapter` ignores the 5 variants with zero `CompanionMode` or mission change, preserves `300_000 us` teleop deadman expiry, answers addressed `512`/`401` with `UNSUPPORTED` (admitted trusted) or `DENIED` (telemetry-only), and stays silent on failed signed admission and off-target commands
