## MODIFIED Requirements

### Requirement: Four-timestamp ping-pong microsecond clock synchronization
`ClockSync` SHALL compute integer `rtt_us`, midpoint `offset_us`, causal bounds `[t3 - t4, t2 - t1]`, and latest accepted `t4_companion_rx_us`, reject `rtt_us > max_rtt_us` or non-monotonic timestamps, clamp post-lock steps to `max_slew_us`, and expose lower-bound translation (`min(offset_us, t3 - t4) - (25 + skew_bound_us(|c - t4|))`, `t3`-floored for `c >= t4`) and `scale_interval_upper_bound_us` (`100 ppm`); under the default trunk lock model, modelled early expiry is `<= 5.285 ms`.

#### Scenario: Convergence to true clock offset under bounded jitter
- **WHEN** valid four-timestamp ping-pong samples `(t1, t2, t3, t4)` with `|d_fwd - d_rev| <= 100 us` and `rtt_us <= max_rtt_us` are observed
- **THEN** the synchronizer locks on the first valid sample and converges within `50 us` of the true offset without float precision loss across multi-hour timestamps

#### Scenario: High-RTT scheduling spike rejected without refreshing accepted-sample age
- **WHEN** an already-locked synchronizer receives a sample whose `rtt_us > max_rtt_us` or has `t4 < t1` or `t3 < t2`
- **THEN** the sample is rejected and the locked offset, causal bounds, and latest accepted `t4_companion_rx_us` remain unchanged

#### Scenario: Causal lower bound and interval skew scaling hold under asymmetry and both skew signs
- **WHEN** `ClockSync` translates timestamps and intervals across asymmetric delays (`d_fwd >> d_rev` or `d_rev == 1 us` at `t4`), `max_slew_us` lag, and `±MAX_CLOCK_SKEW_PPM` crystal skew
- **THEN** lower-bound translation never exceeds true MCU time, scaled interval age never undercounts true MCU stick age, and negative lower-bound MCU timestamps return `None`

#### Scenario: Modelled single-packet early-expiry bound accounts for return delay, slew lag, deductions, and relative oscillator gain
- **WHEN** the trunk clears `ClockSync` lock on `> 1_000_000 us` gaps before the next `Pong` and stages at `c >= t4` within `1_000_000 us` (`rtt_us <= 5_000 us`, `max_slew_us = 500 us`, turnaround `<= 1_000 us`, no unreset clock step, `±100 ppm` skew)
- **THEN** staging shortfall is `<= d_rev_mcu + max(0, (t3 - t4) - offset_us) + 25 + skew_bound_us(sync_age) + delta_sync` (reduced by the `t3` floor; lag zero when `sample_min` controls), and adding `source_age_us` scaling plus hold gain over the remaining freshness window keeps modelled early expiry `<= 5_285 us` alongside the `200_001 us` / `300_001 us` late bounds
