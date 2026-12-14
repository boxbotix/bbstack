## ADDED Requirements

### Requirement: Bounded future-timestamp tolerance and rejection on CommandMux
`CommandMux` SHALL clamp future timestamps only up to its module-local `2_000 us` tolerance past `rx_us` using overflow-safe arithmetic (`rx_us.saturating_add(2_000)`). `update_companion_command` SHALL drop any `producer_mcu_us > rx_us.saturating_add(2_000)` without updating companion liveness, command state, `seen_companion_disarm`, or launch demand. `request_network_arm` SHALL return `Err(NetworkArmReject::ReplayOrStaleRequest)` for `timestamp_us > rx_us.saturating_add(2_000)`.

#### Scenario: Future-stamped companion commands beyond tolerance do not refresh liveness
- **WHEN** `CommandMux::update_companion_command` receives `producer_mcu_us == rx_us + 2_000` vs `rx_us + 2_001` (or `u64::MAX`, or `601_059_724` at `rx_us = 150_000`)
- **THEN** `rx_us + 2_000` clamps to `rx_us` and obeys the `200_000 us` freshness window, whereas `>= rx_us + 2_001` is ignored without mutating companion state so a reset mux stays in `McuFailsafe` and a prior command expires at `200_001 us` from its accepted stamp

#### Scenario: Future-stamped network-arm requests beyond tolerance are rejected
- **WHEN** `CommandMux::request_network_arm` receives an otherwise valid `RcPolicy::Optional` request with `timestamp_us == rx_us + 2_000` vs `timestamp_us == rx_us + 2_001`
- **THEN** `rx_us + 2_000` clamps to `rx_us` and passes the freshness check, whereas `rx_us + 2_001` returns `Err(NetworkArmReject::ReplayOrStaleRequest)` and leaves the mux disarmed
