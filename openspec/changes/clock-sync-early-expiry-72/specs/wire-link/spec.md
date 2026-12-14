## MODIFIED Requirements

### Requirement: Four-timestamp ping-pong microsecond clock synchronization
`ClockSync` SHALL compute integer `rtt_us`, midpoint `offset_us`, causal bounds `[t3 - t4, t2 - t1]`, and latest accepted `t4_companion_rx_us`, reject `rtt_us > max_rtt_us` or non-monotonic timestamps, clamp post-lock midpoint steps to `max_slew_us`, and expose conservative lower-bound translation and `MAX_CLOCK_SKEW_PPM` (`100 ppm`) interval scaling whose modelled single-packet early expiry accounts for deductions and relative MCU gain (`<= d_rev + 285 us <= 5.285 ms`).

#### Scenario: Convergence to true clock offset under bounded jitter
- **WHEN** valid four-timestamp ping-pong samples `(t1, t2, t3, t4)` with `|d_fwd - d_rev| <= 100 us` and `rtt_us <= max_rtt_us` are observed
- **THEN** the synchronizer locks on the first valid sample and converges within `50 us` of the true offset without float precision loss across multi-hour timestamps

#### Scenario: High-RTT scheduling spike rejected without refreshing accepted-sample age
- **WHEN** an already-locked synchronizer receives a sample whose `rtt_us > max_rtt_us` or has `t4 < t1` or `t3 < t2`
- **THEN** the sample is rejected and the locked offset, causal bounds, and latest accepted `t4_companion_rx_us` remain unchanged

#### Scenario: Causal lower bound and interval skew scaling hold under asymmetry and both skew signs
- **WHEN** `ClockSync` translates timestamps and intervals across asymmetric delays (`d_fwd >> d_rev` or `d_rev == 1 us` at `t4`), `max_slew_us` lag, and `±MAX_CLOCK_SKEW_PPM` crystal skew
- **THEN** lower-bound translation never exceeds true MCU time, scaled interval age never undercounts true MCU stick age, and negative lower-bound MCU timestamps return `None`

#### Scenario: Modelled single-packet early-expiry bound combines conservative deduction and +100 ppm MCU gain
- **WHEN** a command is staged within `DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`) under asymmetric return delay `d_rev <= DEFAULT_MAX_RTT_US` (`5_000 us`) and `+MAX_CLOCK_SKEW_PPM` (`+100 ppm`) relative MCU gain
- **THEN** MCU-clock staging shortfall equals `d_rev + CLOCK_DRIFT_GUARD_US + skew_bound_us(sync_age) + delta_sync <= d_rev + 225 us <= 5_225 us` (`+1 us` if RTT skew rounds `d_rev`) and combined physical-time early expiry stays `<= d_rev + 285 us <= 5_285 us` (`5.285 ms`)

### Requirement: Async Tokio companion serial trunk with `RTS`/`CTS`, `ClockSync` scheduler, and link-health reporting
`bbnav::trunk` SHALL configure `8N1` `RTS`/`CTS` (`/dev/ttyAMA3`, `921_600..=3_000_000` bps) and a generic `AsyncRead + AsyncWrite` engine starting staged commands at `None`, exchanging `HelloFrame` and `40 Hz` `Ping`/`Pong` under Wire v3 (`0xc35071fb`), expiring `ClockSync` to `Syncing` past `1_000_000 us` without an accepted `Pong`, gating commands until fresh, scaling timestamps for `±100 ppm` skew, and publishing `McuTelemetry` and `LinkHealthState`.

#### Scenario: Full-duplex loopback converges ClockSync, bounds rejected-Pong drift, and rejects version or echo skew
- **WHEN** `bbnav::trunk` runs over `tokio::io::duplex` against an MCU peer (including sustained over-RTT `Pong` bursts past `1 s` followed by valid `Pong` recovery), serial echo loopback, or mismatched Wire v2/v3 peer
- **THEN** a matching peer locks `ClockSync`, expires to `LinkHealthState::Syncing` with zero commands sent past `1 s` of rejected `Pong`s before recovering and re-delivering fresh commands on the next valid `Pong`, and keeps echo/version-skew peers unlocked

#### Scenario: Startup silence, asymmetric delay, crystal skew, pre-reboot sticks, and dead producer preserve deadlines
- **WHEN** `bbnav::trunk` starts uncommanded, experiences asymmetric `Ping`/`Pong` delay, `±MAX_CLOCK_SKEW_PPM` crystal skew, sustained rejected `Pong`s, near-boot staging, a pre-reboot stick (including `staged_at == t4` with `1 us` return delay), or a dead producer
- **THEN** uncommanded startup emits zero commands, negative lower-bound staging fails closed (`Ok(None)`), velocity clamps by `300_001 us` true stick age, and every dead producer enters `McuFailsafe` by `200_001 us` physical silence

#### Scenario: Single unrefreshed command respects modelled early-expiry lower bound alongside late-expiry upper bound
- **WHEN** `bbnav::trunk` stages a single unrefreshed `HoldPosition` or `TeleopVelocity` command at `sync_age <= DEFAULT_MAX_SYNC_AGE_US` (`1_000_000 us`) under asymmetric return delay `d_rev <= 5_000 us` and `+MAX_CLOCK_SKEW_PPM` relative MCU gain
- **THEN** `CommandMux` still expires failsafe by `200_001 us` and deadman by `300_001 us` physical time while expiring no earlier than the modelled deduction + oscillator-gain bound (`<= d_rev + 285 us <= 5_285 us` / `5.285 ms` early)
