## MODIFIED Requirements

### Requirement: Four-timestamp ping-pong microsecond clock synchronization
`ClockSync` SHALL compute integer `rtt_us`, midpoint `offset_us`, causal bounds `[t3 - t4, t2 - t1]`, and latest accepted `t4_companion_rx_us`, reject `rtt_us > max_rtt_us` or non-monotonic timestamps, clamp post-lock midpoint steps to `max_slew_us`, and expose conservative lower-bound timestamp and interval-age scaling (`OPEN-Q-1`) accounting for propagation asymmetry and `MAX_CLOCK_SKEW_PPM` crystal skew.

#### Scenario: Convergence to true clock offset under bounded jitter
- **WHEN** valid four-timestamp ping-pong samples `(t1, t2, t3, t4)` with `|d_fwd - d_rev| <= 100 us` and `rtt_us <= max_rtt_us` are observed
- **THEN** the synchronizer locks on the first valid sample and converges within `50 us` of the true offset without float precision loss across multi-hour timestamps

#### Scenario: High-RTT scheduling spike rejected without refreshing accepted-sample age
- **WHEN** an already-locked synchronizer receives a sample whose `rtt_us > max_rtt_us` or has `t4 < t1` or `t3 < t2`
- **THEN** the sample is rejected and the locked offset, causal bounds, and latest accepted `t4_companion_rx_us` remain unchanged

#### Scenario: Causal lower bound and interval skew scaling hold under asymmetry and both skew signs
- **WHEN** `ClockSync` translates timestamps and intervals across asymmetric delays (`d_fwd >> d_rev` or `d_rev == 1 us` at `t4`), `max_slew_us` lag, and `±MAX_CLOCK_SKEW_PPM` crystal skew
- **THEN** lower-bound translation never exceeds true MCU time, scaled interval age never undercounts true MCU stick age, and negative lower-bound MCU timestamps return `None`

### Requirement: Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
`bbnav::trunk` SHALL configure `8N1` `RTS`/`CTS` (`/dev/ttyAMA3` at `921_600..=3_000_000` bps) and a generic `AsyncRead + AsyncWrite` engine starting staged commands at `None`, exchanging `HelloFrame` and `40 Hz` `Ping`/`Pong`, bounding rejected-`Pong` drift per `OPEN-Q-1`, gating commands until `ClockSync` is fresh, scaling `source_age_us` for crystal skew, and publishing `McuTelemetry` and `LinkHealthState`.

#### Scenario: Full-duplex loopback converges ClockSync, bounds rejected-Pong drift, and rejects version or echo skew
- **WHEN** `bbnav::trunk` runs over `tokio::io::duplex` against an MCU peer (including sustained over-RTT `Pong` bursts then valid `Pong` recovery), serial echo loopback, or mismatched Wire v2/v3 peer
- **THEN** a matching peer locks `ClockSync`, bounds or gates stale extrapolation across rejected `Pong`s before recovering on a valid `Pong`, and keeps echo/version-skew peers unlocked with zero commands sent

#### Scenario: Startup silence, asymmetric delay, crystal skew, pre-reboot sticks, and dead producer preserve deadlines
- **WHEN** `bbnav::trunk` starts uncommanded, experiences asymmetric `Ping`/`Pong` delay, `±MAX_CLOCK_SKEW_PPM` crystal skew, sustained rejected `Pong`s, near-boot staging, a pre-reboot stick (including `staged_at == t4` with `1 us` return delay), or a dead producer
- **THEN** uncommanded startup emits zero commands, negative lower-bound staging fails closed, velocity clamps by `300_001 us` true stick age, and every dead producer enters `McuFailsafe` by `200_001 us` physical silence
