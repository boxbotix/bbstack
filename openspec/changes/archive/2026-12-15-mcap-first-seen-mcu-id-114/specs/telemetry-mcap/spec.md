## MODIFIED Requirements

### Requirement: Recorder clock semantics and vehicle identity metadata
Each message SHALL carry `log_time` = companion monotonic time at receipt or, for `/companion/command`, local write completion (ns since trunk start) and `publish_time` = MCU time mapped by `ClockSync` offset (encode-time for commands) when locked and fitting unsigned ns, else `log_time` (raw MCU timestamp and offset kept). The file SHALL hold `clock` (UNIX + monotonic start) and `vehicle` (`--sysid`, default `1`; first valid domain & non-null build id delivered; schema hash; `bbnav` version).

#### Scenario: Recording carries clock anchor and vehicle identity
- **WHEN** a recording made with `--sysid 7` after `ClockSync` locks is read back
- **THEN** the `vehicle` metadata names system id `7`, the first valid telemetry domain delivered to the recorder, and the first non-null MCU build id delivered to the recorder, the `clock` metadata holds a wall-clock and monotonic pair, and each `/mcu/telemetry` message's `publish_time` equals its `uptime_us` shifted by the recorded `ClockSync` offset

#### Scenario: Multi-boot recording preserves first-seen MCU identity in vehicle metadata
- **WHEN** a single recording spans an MCU reboot or build change emitting two distinct identified `Hello` frames and distinguishable valid telemetry domains (including unidentified health snapshots before the first `Hello`)
- **THEN** `vehicle` metadata independently records the first valid telemetry domain and the first non-null MCU build id delivered to the recorder, while per-event `/mcu/telemetry` and `/trunk/health` retain each delivered event's live domain and build id
- **AND** when the tap delivers identified health snapshots for both boots, `/trunk/health` preserves both build ids in order and `vehicle` metadata keeps the first boot's build id; when both `Hello` frames arrive before any health publication, `vehicle` metadata records the first non-null build id actually delivered on `/trunk/health`

#### Scenario: Delayed command write records write completion in log_time while keeping producer timestamp
- **WHEN** a locked trunk sends a valid pre-lock startup `CompanionCommand` (whose backdated producer timestamp maps below zero) and a subsequent representable `CompanionCommand` through a delayed writer inside the bounded write timeout, while a later command write exceeds the timeout
- **THEN** each accepted `/companion/command` message's `log_time` falls within the independently observed local write-completion window rather than the pre-write encode instant, its `producer_mcu_us` matches the peer-decoded wire command, and its `clock_offset_us` keeps the encode-time offset
- **AND** `publish_time` equals `producer_mcu_us` mapped by that encode-time offset when representable in unsigned nanoseconds or falls back to `log_time` when it falls outside unsigned nanoseconds, while the timed-out write is excluded from `/companion/command`
