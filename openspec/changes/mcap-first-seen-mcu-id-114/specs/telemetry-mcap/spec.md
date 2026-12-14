## MODIFIED Requirements

### Requirement: Recorder clock semantics and vehicle identity metadata
Each message SHALL carry `log_time` = companion monotonic time at receipt or send (ns since trunk start) and `publish_time` = MCU time mapped onto the companion clock by the `ClockSync` offset when locked, else `log_time`. The file SHALL hold a `clock` metadata record (wall-clock UNIX time paired with companion monotonic time at start) and a `vehicle` record (system id from `--sysid`, default `1`; first-seen domain and identified MCU build id; wire schema hash; `bbnav` version).

#### Scenario: Recording carries clock anchor and vehicle identity
- **WHEN** a recording made with `--sysid 7` after `ClockSync` locks is read back
- **THEN** the `vehicle` metadata names system id `7`, the first observed domain, and the first observed MCU build id, the `clock` metadata holds a wall-clock and monotonic pair, and each `/mcu/telemetry` message's `publish_time` equals its `uptime_us` shifted by the recorded `ClockSync` offset

#### Scenario: Multi-boot recording preserves first-seen MCU identity in vehicle metadata
- **WHEN** a single recording spans an MCU reboot or build change that emits two distinct identified `Hello` frames and distinguishable telemetry domains (including any unidentified health snapshots before the first `Hello`)
- **THEN** the `vehicle` metadata records the first observed domain and the first observed MCU build id together, while per-event `/mcu/telemetry` and `/trunk/health` messages preserve both domains and both build ids in order
