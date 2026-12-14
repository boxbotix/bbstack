## ADDED Requirements

### Requirement: Pre-Hello MCU command gate and session-invalidation Hello re-handshake
`McuTrunkEndpoint` SHALL reject `CompanionFrame::Command` until a companion `HelloFrame` arrives after boot, `reset()`, or `reseed_session_nonce()`, counting drops in `pre_hello_commands` without updating `last_cmd_seq`, `latest_command`, `latest_transport_rx_mcu_us`, or `rx_frames_ok` while still accepting `Ping` and `Hello`. `CompanionTrunkCore::invalidate_clock_session` SHALL clear outbound `Hello` pacing so the companion immediately re-handshakes after reset or stale recovery.

#### Scenario: Pre-Hello commands after MCU boot or reset are rejected until companion Hello completes
- **WHEN** `McuTrunkEndpoint` boots, resets, or reseeds its session nonce and ingests a `CompanionFrame::Command` before any `CompanionFrame::Hello`, followed by a `Ping`, a `Hello`, and a second `Command`
- **THEN** the first command increments `pre_hello_commands` with `latest_command == None` and `rx_frames_ok` unchanged, the `Ping` queues a `Pong`, and the post-`Hello` command surfaces in `latest_command`

#### Scenario: Pre-reset command cannot hold CompanionAutonomous across an MCU warm reset
- **WHEN** a command stamped with a pre-reset offset (`producer_mcu_us = 601_059_724` at post-reset `rx_us = 150_000`) or a low-uptime pre-reset command arrives at a freshly reset `McuTrunkEndpoint` and `CommandMux` before post-reset `Hello` and `ClockSync` lock
- **THEN** neither pre-reset command holds `CompanionAutonomous`, and `CommandMux` remains in `McuFailsafe` until a post-reset companion `Hello`, clock lock, and fresh command arrive
