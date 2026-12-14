## ADDED Requirements

### Requirement: Current-MCU-session command binding across boot, reset, and reseed
Under Wire v4 (`WIRE_PROTOCOL_VERSION = 4`), `CompanionCommand` SHALL echo `mcu_session_nonce: u32` from the MCU's `HelloFrame`. `McuTrunkEndpoint` SHALL accept `CompanionFrame::Command` only when `cmd.mcu_session_nonce == self.session_nonce`, rejecting mismatches without advancing `last_cmd_seq`, refreshing liveness, or incrementing `rx_frames_ok`. `CompanionTrunkCore::invalidate_clock_session` SHALL clear `peer_hello` and withhold commands until a new MCU `HelloFrame` arrives.

#### Scenario: Old periodic Hello followed by an otherwise-fresh pre-reset command is rejected
- **WHEN** a freshly reset `McuTrunkEndpoint` (with a new `session_nonce`) and `CommandMux` receive a queued pre-reset `CompanionFrame::Hello` followed by a pre-reset `CompanionCommand` stamped `149_000 us` (with the old `mcu_session_nonce`) at `rx_us = 150_000 us`
- **THEN** the endpoint rejects the command without advancing `last_cmd_seq` or refreshing liveness, `CommandMux` stays in `McuFailsafe`, and a subsequent command carrying the new `session_nonce` and valid timestamp recovers cleanly

#### Scenario: Pre-reset command with old clock offset cannot hold CompanionAutonomous across MCU reset
- **WHEN** a command staged and encoded under a pre-reset clock offset (`producer_mcu_us = 601_059_724`, old `mcu_session_nonce`) arrives at post-reset `rx_us = 150_000` on a reset `McuTrunkEndpoint` and `CommandMux`
- **THEN** both session-nonce validation and the `2_000 us` future-timestamp check reject it, `CommandMux` stays in `McuFailsafe`, and recovery succeeds once the companion ingests the new MCU `Hello`, locks `ClockSync`, and sends a new-session command
