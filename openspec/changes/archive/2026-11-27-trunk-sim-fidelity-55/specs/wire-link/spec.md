## ADDED Requirements

### Requirement: CTS-only trunk stall is bounded by clock-sync lock expiry
`bbnav::trunk` SHALL stop encoding `CompanionCommand` frames once no `Pong` has been accepted for more than `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`), even while valid MCU frames keep arriving (a CTS-only outbound stall with RX alive), so the outbound backlog is bounded to frames staged before the lock lapsed and the MCU discards those by producer age on release.

#### Scenario: RX alive, Pongs absent past the sync age
- **WHEN** a locked trunk core keeps ingesting valid `McuTelemetry` within `stale_timeout_us` but accepts no `Pong` for more than `1_000_000 us`
- **THEN** link health reports `Syncing` rather than `Healthy` or `Stale`, and encoding a fresh `CompanionCommand` yields no frame
