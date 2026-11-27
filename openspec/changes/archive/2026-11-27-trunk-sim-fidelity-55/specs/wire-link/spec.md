## ADDED Requirements

### Requirement: CTS-only trunk stall is bounded by clock-sync lock expiry
`bbnav::trunk` SHALL stop encoding `CompanionCommand` frames once no `Pong` has been accepted for more than `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`), even while valid MCU frames keep arriving (a CTS-only outbound stall with RX alive), so the outbound backlog holds only frames staged before the lock lapsed. When the stall clears, `CommandMux` judges each released command by its own producer age: a queued command still within `COMPANION_TIMEOUT_US` (`200_000 us`) of its producer stamp is accepted and restores companion authority on that setpoint, and a queued command older than that is discarded, leaving the mux in `McuFailsafe` until a fresh command is encoded after `ClockSync` re-locks.

#### Scenario: RX alive, Pongs absent past the sync age
- **WHEN** a locked trunk core keeps ingesting valid `McuTelemetry` within `stale_timeout_us` but accepts no `Pong` for more than `1_000_000 us`
- **THEN** link health reports `Syncing` rather than `Healthy` or `Stale`, encoding a fresh `CompanionCommand` yields no frame, and the last command encoded before the lapse, released to the MCU with no further `Pong`, selects companion authority when released `10 ms` after staging and leaves `McuFailsafe` selected when released more than `200 ms` after staging
