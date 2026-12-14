## MODIFIED Requirements

### Requirement: Recorder clock semantics and vehicle identity metadata
Each message SHALL carry `log_time` = companion monotonic time at receipt or, for `/companion/command`, at local write completion (ns since trunk start) and `publish_time` = MCU time mapped by the `ClockSync` offset (encode-time offset for commands) when locked, else `log_time`. The file SHALL hold `clock` (wall-clock UNIX + monotonic pair at start) and `vehicle` (`--sysid`, default `1`; domain; MCU build id; wire schema hash; `bbnav` version) metadata.

#### Scenario: Recording carries clock anchor and vehicle identity
- **WHEN** a recording made with `--sysid 7` after `ClockSync` locks is read back
- **THEN** the `vehicle` metadata names system id `7` and the observed domain, the `clock` metadata holds a wall-clock and monotonic pair, and each `/mcu/telemetry` message's `publish_time` equals its `uptime_us` shifted by the recorded `ClockSync` offset

#### Scenario: Delayed command write records write completion in log_time while keeping producer timestamp
- **WHEN** a locked trunk sends a `CompanionCommand` through a writer that delays completion inside the bounded write timeout before succeeding, while a subsequent command write exceeds the write timeout
- **THEN** the accepted `/companion/command` message's `log_time` falls within the independently observed local write-completion window rather than the pre-write encode instant, its `producer_mcu_us` matches the wire command decoded by the peer and its `publish_time` remains anchored to that original producer timestamp via the encode-time `ClockSync` offset, and the timed-out write is excluded from `/companion/command`
