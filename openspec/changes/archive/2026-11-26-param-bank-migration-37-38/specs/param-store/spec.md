## ADDED Requirements

### Requirement: Versioned `256`-byte `BBPM` `v2` migration and newer-schema preservation
`bbcore::param` SHALL write `256`-byte (`32`-byte-aligned, `240`-byte payload) `BBPM` `v2` records carrying IMU calibration, board/RC policy, and per-domain controller gains, losslessly up-migrating existing `64`-byte `BBPM` `v1` records on read with zero boot Flash writes, and refusing to overwrite or format storage when a `CRC-32C`-valid record with `version > PARAM_SCHEMA_VERSION` is present.

#### Scenario: `v1` calibration upgrades losslessly to `v2` while `version > 2` records stay intact
- **WHEN** `ParamStore` loads a sector containing `64`-byte `BBPM` `v1` records (followed by `v2` saves and A/B compaction), or encounters a `CRC-32C`-valid record stamped with `version = 3`
- **THEN** `v1` calibration, domain, PWM rate, `RcReceiverMode`, and `RcPolicy` load verbatim alongside default `DomainGains` with zero boot writes, subsequent saves append `256`-byte `v2` records, and a `version = 3` store returns `UnsupportedNewerVersion` and refuses `save` or `format_with_defaults` while holding `BootParamState` at `all_zero_safe()`
