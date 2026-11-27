## ADDED Requirements

### Requirement: CTS-only trunk stall is bounded by clock-sync lock expiry
`bbnav::trunk` SHALL stop encoding `CompanionCommand` frames once no `Pong` has been accepted for more than `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`), even while valid MCU frames keep arriving (a CTS-only outbound stall with RX alive), so the outbound backlog holds only frames staged before the lock lapsed. Lock loss stops new command frames only. When the stall clears, a queued command still within `COMPANION_TIMEOUT_US` (`200_000 us`) of its producer stamp remains eligible under `CommandMux`'s usual source-freshness and RC/authority rules (a command whose source stamp is already too old is still rejected), and a queued command past its producer window is discarded; if no command is accepted, the mux stays in `McuFailsafe` until a fresh command is encoded after `ClockSync` re-locks.

#### Scenario: RX alive, Pongs absent past the sync age
- **WHEN** a locked trunk core keeps ingesting valid `McuTelemetry` within `stale_timeout_us` but accepts no `Pong` for more than `1_000_000 us`
- **THEN** link health reports `Syncing` rather than `Healthy` or `Stale`, encoding a fresh `CompanionCommand` yields no frame, and, for a fresh-source `HoldPosition` (source age `0`) encoded at the last locked instant on an RC-optional mux with no RC override, releasing it to the MCU with no further `Pong` selects `CompanionAutonomous` when released `10 ms` after staging and leaves `McuFailsafe` selected when released more than `200 ms` after staging
