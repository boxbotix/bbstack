## ADDED Requirements

### Requirement: 0xB1 vehicle setup, parameter, and preflight wire contract
`docs/architecture/mavlink-0xb1-setup-contract.md` SHALL publish the binding Slice-1 `0xB1` setup contract (`#227`/`#228`–`#231`/`bbops#202`): § 1 wire tables, `CRC_EXTRA`, and constants for `#20`–`#23` and `#148` pinned to `common.xml`/`standard.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`, the verbatim 6-item owner roadmap and permanent 9-parameter read-only fence (`#227` `issuecomment-8289930120`), and the `#64` adoption record, with `#228`–`#231` runtime rules marked provisional.

#### Scenario: Binding wire tables, permanent read-only fence, and owner roadmap with provisional runtime rules
- **WHEN** `docs/architecture/mavlink-0xb1-setup-contract.md` is audited against `common.xml`/`standard.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`, `#227` `issuecomment-8289930120`, and `docs/architecture/ras-a-iop-v1.2-assessment.md`
- **THEN** § 1 pins exact wire layouts, `CRC_EXTRA`, and constants for `#20`–`#23`, `#148`, `512`, `401`, `MAV_SYS_STATUS_PREARM_CHECK`, `MAV_PARAM_TYPE_*`, and `MAV_PROTOCOL_CAPABILITY_*`, and quotes the 6-item roadmap, permanent read-only fence, and `#64` adoption record as binding
- **AND** runtime behaviour rules for `#228`–`#231` carry an explicit provisional status banner until each slice's approved design and executable tests adopt or revise them

### Requirement: Sans-I/O PARAM_* and AUTOPILOT_VERSION wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O codecs, `CRC_EXTRA`, and constants (`#20`–`#23`, `#148` up to `78 B` with `uid2`, `512`, `401`, `MAV_SYS_STATUS_PREARM_CHECK`, `MAV_PARAM_TYPE_*`, `MAV_PROTOCOL_CAPABILITY_*`, `MAV_RESULT_TEMPORARILY_REJECTED`) matching `docs/architecture/mavlink-0xb1-setup-contract.md`. In Slice 1 (`#227`), `MavlinkEdgeAdapter` SHALL ignore the five variants in `evaluate_trusted` (`// shortcut:`) with unchanged dispatch and ingress.

#### Scenario: Golden PARAM_* and AUTOPILOT_VERSION codecs, #148 uid2 trimming, chunked stream-resync, and unchanged Slice-1 dispatch
- **WHEN** all 5 setup messages (including `#148` zeroed `uid2` trimmed `<= 60 B`, populated `78 B` `uid2`, and full/NUL-padded `param_id`) are coded against pinned XML fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#37`–`#41`/`#70`/`#110`/`#256`/`#300` in `MavlinkStreamParser`
- **AND** decoded setup frames and addressed/off-target `512`/`401` `COMMAND_LONG`s hit `MavlinkEdgeAdapter` across `LoopbackTrusted`, `UntrustedNetworkTelemetryOnly`, and `NetworkSigned` (admitted and failed admission) during active teleop
- **THEN** all 5 messages match the wire tables and `CRC_EXTRA` (`214`, `159`, `220`, `168`, `178`), excluded IDs fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** `MavlinkEdgeAdapter` ignores the 5 variants with zero `CompanionMode` or mission change, preserves `300_000 us` teleop deadman expiry, answers addressed `512`/`401` with `UNSUPPORTED` (admitted trusted) or `DENIED` (telemetry-only), and stays silent on failed signed admission and off-target commands
