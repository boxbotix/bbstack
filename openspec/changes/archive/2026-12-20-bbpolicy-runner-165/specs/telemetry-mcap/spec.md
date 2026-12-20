## ADDED Requirements

### Requirement: Self-describing `/policy/observation` and `/policy/action` `.mcap` and Foxglove channels
`bbnav::mcap_log` SHALL add `/policy/observation` (`bbnav.PolicyObservationRecord`) and `/policy/action` (`bbnav.PolicyActionRecord`) as `json` + embedded `jsonschema` channels across `McapRecorder` and read-only `FoxgloveLive`, sharing `/bbnav/recorder_drops` accounting. Fail-closed non-finite floats SHALL serialize as `null` (`Option<f32>`) with the rejection reason, using companion monotonic `log_time` and `publish_time = log_time`.

#### Scenario: Policy observations, actions, and fail-closed ticks record to `.mcap` and stream on Foxglove
- **WHEN** a policy-enabled trunk run executes healthy and fail-closed (including non-finite input/output) ticks with `--mcap-out` and `--foxglove-listen 127.0.0.1:0`
- **THEN** an independent MCAP reader and a connected Foxglove WebSocket client both receive `/policy/observation` and `/policy/action` schemas and messages validating against their embedded `jsonschema`, fail-closed ticks serialize non-finite values as `null` with their rejection reason, existing four channels remain unchanged, and Foxglove advertises no client-publish, parameter, or service capabilities
