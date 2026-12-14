// SPDX-License-Identifier: Apache-2.0 OR MIT

/// Default maximum round-trip delay (`5_000 us` = 5 ms) accepted for UART ping-pong clock sync.
pub const DEFAULT_MAX_RTT_US: u64 = 5_000;

/// Default maximum per-sample clock offset step (`500 us`) applied after initial lock.
pub const DEFAULT_MAX_SLEW_US: u64 = 500;

/// Base quantisation and short-interval jitter margin (`25 us`) subtracted from causal
/// clock-offset lower bounds in addition to proportional [`MAX_CLOCK_SKEW_PPM`] rate scaling.
pub const CLOCK_DRIFT_GUARD_US: u64 = 25;

/// Worst-case differential crystal frequency skew (`100 ppm`: covering two independent `±50 ppm`
/// oscillators across temperature and aging) applied to clock-offset extrapolation and relative
/// interval-age bounds.
pub const MAX_CLOCK_SKEW_PPM: u64 = 100;

/// Default maximum companion time (`1_000_000 us` = `1 s`, `40` `Ping` intervals at `40 Hz`)
/// allowed since the latest accepted `Pong` before `ClockSync` lock expires back to `Syncing`.
pub const DEFAULT_MAX_SYNC_AGE_US: u64 = 1_000_000;

/// Computes `ceil(span_us * MAX_CLOCK_SKEW_PPM / 1_000_000)` using exact `u128` integer
/// arithmetic without intermediate overflow.
#[inline]
#[must_use]
pub const fn skew_bound_us(span_us: u64) -> u64 {
    ((span_us as u128) * (MAX_CLOCK_SKEW_PPM as u128)).div_ceil(1_000_000) as u64
}

/// Conservatively scales a companion-measured elapsed interval `span_us` into an upper bound on
/// true MCU elapsed microseconds (`span_us + skew_bound_us(span_us)`), ensuring a slow companion
/// crystal (`-MAX_CLOCK_SKEW_PPM`) never undercounts stick or setpoint age.
#[inline]
#[must_use]
pub const fn scale_interval_upper_bound_us(span_us: u64) -> u64 {
    span_us.saturating_add(skew_bound_us(span_us))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockSyncSample {
    /// Current filtered MCU-minus-companion clock offset (`mcu_us - companion_us`).
    pub offset_us: i64,
    /// Measured round-trip wire delay `(t4 - t1) - (t3 - t2)` for this sample.
    pub rtt_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClockSyncReject {
    /// Companion RX timestamp preceded companion TX timestamp (`t4 < t1`),
    /// MCU TX preceded MCU RX (`t3 < t2`), or MCU turnaround exceeded total elapsed time.
    NonMonotonicTimestamps,
    /// Sample round-trip delay exceeded configured `max_rtt_us`.
    RttTooHigh { rtt_us: u64, max_rtt_us: u64 },
    /// Computed clock offset overflowed signed 64-bit microsecond representation.
    OffsetOverflow,
}

/// Deterministic four-timestamp ping-pong microsecond clock synchronizer.
///
/// Computes exact integer microsecond round-trip delay, midpoint offset, and causal sample bounds:
/// - `rtt_us = (t4 - t1) - (t3 - t2)`
/// - `raw_offset_us = ((t2 - t1) + (t3 - t4)) / 2`
/// - `sample_offset_bounds_us = (t3 - t4, t2 - t1)` (`t3 - t4 <= true_offset <= t2 - t1`)
///
/// Rejects scheduling spikes (`rtt_us > max_rtt_us`) and bounds post-lock midpoint updates
/// to `±max_slew_us` per sample.
// shortcut: steps offset without PLL rate-estimation, bounded by MAX_CLOCK_SKEW_PPM + DEFAULT_MAX_SYNC_AGE_US; upgrade if Ping cadence drops below 1 Hz
#[derive(Debug, Clone, Copy)]
pub struct ClockSync {
    max_rtt_us: u64,
    max_slew_us: u64,
    offset_us: Option<i64>,
    sample_offset_bounds_us: Option<(i64, i64)>,
    last_pong_t3_t4_us: Option<(u64, u64)>,
    last_rtt_us: Option<u64>,
    valid_samples: u32,
    rejected_samples: u32,
}

impl Default for ClockSync {
    fn default() -> Self {
        Self::new(DEFAULT_MAX_RTT_US, DEFAULT_MAX_SLEW_US)
    }
}

impl ClockSync {
    pub const fn new(max_rtt_us: u64, max_slew_us: u64) -> Self {
        Self {
            max_rtt_us,
            max_slew_us,
            offset_us: None,
            sample_offset_bounds_us: None,
            last_pong_t3_t4_us: None,
            last_rtt_us: None,
            valid_samples: 0,
            rejected_samples: 0,
        }
    }

    pub const fn is_locked(&self) -> bool {
        self.offset_us.is_some()
    }

    pub const fn offset_us(&self) -> Option<i64> {
        self.offset_us
    }

    /// Returns the latest valid sample's causal offset interval `(t3 - t4, t2 - t1)` in
    /// microseconds (`sample_min_offset_us <= true_offset_us <= sample_max_offset_us`),
    /// or `None` if unlocked.
    pub const fn sample_offset_bounds_us(&self) -> Option<(i64, i64)> {
        self.sample_offset_bounds_us
    }

    /// Returns the companion RX timestamp (`t4_companion_rx_us`) of the latest accepted sample,
    /// or `None` if unlocked. Rejected samples never update this timestamp.
    pub const fn last_accepted_t4_us(&self) -> Option<u64> {
        match self.last_pong_t3_t4_us {
            Some((_t3_us, t4_us)) => Some(t4_us),
            None => None,
        }
    }

    /// Clears the active clock lock, causal bounds, and accepted-sample anchor while preserving
    /// cumulative `valid_samples` / `rejected_samples` counters (used when accepted-`Pong` age
    /// exceeds `max_sync_age_us` while transport RX remains alive).
    pub fn clear_lock(&mut self) {
        self.offset_us = None;
        self.sample_offset_bounds_us = None;
        self.last_pong_t3_t4_us = None;
        self.last_rtt_us = None;
    }

    pub const fn last_rtt_us(&self) -> Option<u64> {
        self.last_rtt_us
    }

    pub const fn valid_samples(&self) -> u32 {
        self.valid_samples
    }

    pub const fn rejected_samples(&self) -> u32 {
        self.rejected_samples
    }

    /// Observes a four-timestamp ping-pong exchange:
    /// - `t1_companion_tx_us`: companion monotonic clock when `Ping` was sent
    /// - `t2_mcu_rx_us`: MCU monotonic clock when `Ping` arrived
    /// - `t3_mcu_tx_us`: MCU monotonic clock when `Pong` was transmitted
    /// - `t4_companion_rx_us`: companion monotonic clock when `Pong` arrived
    pub fn observe(
        &mut self,
        t1_companion_tx_us: u64,
        t2_mcu_rx_us: u64,
        t3_mcu_tx_us: u64,
        t4_companion_rx_us: u64,
    ) -> Result<ClockSyncSample, ClockSyncReject> {
        if t4_companion_rx_us < t1_companion_tx_us || t3_mcu_tx_us < t2_mcu_rx_us {
            self.rejected_samples = self.rejected_samples.saturating_add(1);
            return Err(ClockSyncReject::NonMonotonicTimestamps);
        }

        let companion_elapsed_us = t4_companion_rx_us - t1_companion_tx_us;
        let mcu_turnaround_us = t3_mcu_tx_us - t2_mcu_rx_us;
        if mcu_turnaround_us > companion_elapsed_us {
            self.rejected_samples = self.rejected_samples.saturating_add(1);
            return Err(ClockSyncReject::NonMonotonicTimestamps);
        }

        let rtt_us = companion_elapsed_us - mcu_turnaround_us;
        if rtt_us > self.max_rtt_us {
            self.rejected_samples = self.rejected_samples.saturating_add(1);
            return Err(ClockSyncReject::RttTooHigh {
                rtt_us,
                max_rtt_us: self.max_rtt_us,
            });
        }

        let t1 = i128::from(t1_companion_tx_us);
        let t2 = i128::from(t2_mcu_rx_us);
        let t3 = i128::from(t3_mcu_tx_us);
        let t4 = i128::from(t4_companion_rx_us);

        let sample_min_i128 = t3 - t4;
        let sample_max_i128 = t2 - t1;
        let (Ok(sample_min_offset), Ok(sample_max_offset)) = (
            i64::try_from(sample_min_i128),
            i64::try_from(sample_max_i128),
        ) else {
            self.rejected_samples = self.rejected_samples.saturating_add(1);
            return Err(ClockSyncReject::OffsetOverflow);
        };

        let raw_offset = ((sample_min_i128 + sample_max_i128) / 2) as i64;

        let next_offset = match self.offset_us {
            None => raw_offset,
            Some(prev) => {
                let delta = i128::from(raw_offset) - i128::from(prev);
                let slew_limit = i128::from(self.max_slew_us);
                let clamped_delta = delta.clamp(-slew_limit, slew_limit);
                (i128::from(prev) + clamped_delta) as i64
            }
        };

        self.offset_us = Some(next_offset);
        self.sample_offset_bounds_us = Some((sample_min_offset, sample_max_offset));
        self.last_pong_t3_t4_us = Some((t3_mcu_tx_us, t4_companion_rx_us));
        self.last_rtt_us = Some(rtt_us);
        self.valid_samples = self.valid_samples.saturating_add(1);

        Ok(ClockSyncSample {
            offset_us: next_offset,
            rtt_us,
        })
    }

    /// Converts a companion monotonic timestamp (`u64` microseconds) into the estimated
    /// MCU monotonic time domain (`companion_us + offset_us`), returning `None` if unlocked
    /// or if the translated timestamp would be negative / overflow `u64`.
    pub fn companion_to_mcu_us(&self, companion_us: u64) -> Option<u64> {
        let offset = self.offset_us?;
        let translated = i128::from(companion_us) + i128::from(offset);
        u64::try_from(translated).ok()
    }

    /// Converts a companion monotonic timestamp (`u64` microseconds) into a conservative
    /// lower-bound MCU monotonic timestamp:
    /// `companion_us + min(offset_us, t3 - t4) - (CLOCK_DRIFT_GUARD_US + skew_bound_us(|companion_us - t4|))`,
    /// floored at `t3_mcu_tx_us` when `companion_us >= t4_companion_rx_us` because `Pong` receipt
    /// at `t4` causally follows `Pong` transmission at MCU uptime `t3 >= 0`.
    ///
    /// # Modelled Early-Expiry Shortfall (`companion_us >= t4`)
    ///
    /// Let `d_rev_mcu = M_4 - t3` be the MCU elapsed return interval at `t4`, `sync_age = companion_us - t4`,
    /// `slew_lag = max(0, (t3 - t4) - offset_us)` (`0` when `t3 - t4` controls `min(offset_us, t3 - t4)`),
    /// and `delta_sync = (M_s - M_4) - sync_age` be actual relative MCU clock gain across `sync_age`.
    /// Because the `t3` floor can only increase the returned timestamp, the MCU-clock staging shortfall
    /// satisfies:
    ///
    /// `M_s - producer_mcu_us <= d_rev_mcu + slew_lag + CLOCK_DRIFT_GUARD_US + skew_bound_us(sync_age) + delta_sync`
    ///
    /// Writing `t3 - t4 = Delta(t4) - d_rev_mcu`, the effective delay term equals
    /// `d_eff = d_rev_mcu + slew_lag = max(d_rev_mcu, Delta(t4) - offset_us)`. Under the default
    /// trunk lock model (`DEFAULT_MAX_RTT_US = 5_000 us`, `DEFAULT_MAX_SLEW_US = 500 us`,
    /// `DEFAULT_MAX_SYNC_AGE_US = 1_000_000 us`, `±MAX_CLOCK_SKEW_PPM = ±100 ppm`, no unreset clock
    /// step, and bounded MCU ISR turnaround `<= 1_000 us`), the caller MUST call [`Self::clear_lock`]
    /// whenever the gap since [`Self::last_accepted_t4_us`] exceeds `DEFAULT_MAX_SYNC_AGE_US`
    /// **before** calling [`Self::observe`] on the next `Pong` (as `bbnav::trunk::CompanionTrunkCore`
    /// does in `expire_if_stale`) as well as before staging. `ClockSync::observe` does not enforce
    /// this gap limit internally: direct callers that retain a lock across `> 1_000_000 us` gaps can
    /// accumulate `slew_lag > 5_000 us` (e.g. `5_527 us` shortfall after a `60 s` `+100 ppm` gap)
    /// until `clear_lock()` or subsequent slewing catches up. With the caller-enforced `1 s` reset,
    /// `d_rev_mcu <= 5_001 us` (including `+100 ppm` RTT rounding) and `Delta(t4) - offset_us <= 2_501 us`
    /// by induction across retained samples because `max_slew_us = 500 us` outpaces `<= 100 us` drift
    /// per `1 s` window. Adding `CLOCK_DRIFT_GUARD_US` (`25 us`), `skew_bound_us(sync_age) + delta_sync`
    /// (`<= 200 us`), and physical-time `source_age_us` scaling plus hold gain over the remaining
    /// freshness window (`<= 31 us` for `source_age + hold <= 300_000 us`; under `-100 ppm` slow MCU,
    /// `delta_sync` cancels sync skew while `source_age_us` adds `<= 60 us`) bounds modelled
    /// single-packet early expiry to `<= 5_285 us` (`5.285 ms`, with rounding headroom).
    ///
    /// Returns `None` if unlocked, if the lower-bound MCU timestamp is negative (precedes or
    /// cannot be causally separated from the MCU boot epoch), or if it overflows `u64`.
    pub fn companion_to_mcu_lower_bound_us(&self, companion_us: u64) -> Option<u64> {
        let offset = self.offset_us?;
        let (sample_min, _sample_max) = self.sample_offset_bounds_us?;
        let (last_t3_us, last_t4_us) = self.last_pong_t3_t4_us?;
        let span_from_t4_us = companion_us.abs_diff(last_t4_us);
        let drift_guard_us = CLOCK_DRIFT_GUARD_US.saturating_add(skew_bound_us(span_from_t4_us));
        let lower_offset = i128::from(offset.min(sample_min)) - i128::from(drift_guard_us);
        let raw_translated = i128::from(companion_us) + lower_offset;
        let translated = if companion_us >= last_t4_us {
            raw_translated.max(i128::from(last_t3_us))
        } else {
            raw_translated
        };
        u64::try_from(translated).ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // spec: wire-link / Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn is_locked_remains_false_until_first_valid_sample_locks_offset() {
        let mut sync = ClockSync::default();
        assert!(!sync.is_locked());
        assert_eq!(sync.offset_us(), None);
        assert_eq!(sync.sample_offset_bounds_us(), None);
        assert_eq!(sync.companion_to_mcu_lower_bound_us(0), None);
        assert_eq!(sync.last_rtt_us(), None);
        assert_eq!(sync.valid_samples(), 0);
        assert_eq!(sync.rejected_samples(), 0);

        // A rejected sample before lock (rtt = 5_001 > DEFAULT_MAX_RTT_US = 5_000) must leave
        // the synchronizer unlocked.
        assert_eq!(
            sync.observe(1_000, 11_000, 11_050, 6_051),
            Err(ClockSyncReject::RttTooHigh {
                rtt_us: 5_001,
                max_rtt_us: DEFAULT_MAX_RTT_US,
            })
        );
        assert!(!sync.is_locked());
        assert_eq!(sync.offset_us(), None);
        assert_eq!(sync.sample_offset_bounds_us(), None);
        assert_eq!(sync.last_rtt_us(), None);
        assert_eq!(sync.valid_samples(), 0);
        assert_eq!(sync.rejected_samples(), 1);

        // First valid sample (t1=10_000, t2=22_500, t3=22_550, t4=15_050):
        // reference oracle: rtt = (15_050 - 10_000) - (22_550 - 22_500) = 5_000 us,
        // offset = ((22_500 - 10_000) + (22_550 - 15_050)) / 2 = (12_500 + 7_500) / 2 = 10_000 us.
        let sample = sync.observe(10_000, 22_500, 22_550, 15_050).unwrap();
        assert!(sync.is_locked());
        assert_eq!(
            sample,
            ClockSyncSample {
                offset_us: 10_000,
                rtt_us: DEFAULT_MAX_RTT_US,
            }
        );
        assert_eq!(sync.offset_us(), Some(10_000));
        assert_eq!(sync.sample_offset_bounds_us(), Some((7_500, 12_500)));
        assert_eq!(sync.last_rtt_us(), Some(DEFAULT_MAX_RTT_US));
        assert_eq!(sync.valid_samples(), 1);
        assert_eq!(sync.rejected_samples(), 1);
    }

    // spec: wire-link / Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn observe_accepts_exact_max_rtt_boundary_and_rejects_one_microsecond_above() {
        let max_rtt_us: u64 = 5_000;
        let mut sync = ClockSync::new(max_rtt_us, 500);

        // Exact inclusive upper bound: rtt_us == max_rtt_us (5_000 us) MUST be accepted.
        // Reference values: true_offset = +30_000 us, d_fwd = 2_500 us, turnaround = 80 us, d_rev = 2_500 us
        // -> t1 = 100_000, t2 = 132_500, t3 = 132_580, t4 = 105_080.
        let at_limit = sync.observe(100_000, 132_500, 132_580, 105_080).unwrap();
        assert_eq!(
            at_limit,
            ClockSyncSample {
                offset_us: 30_000,
                rtt_us: 5_000,
            }
        );
        assert!(sync.is_locked());
        assert_eq!(sync.last_rtt_us(), Some(5_000));
        assert_eq!(sync.valid_samples(), 1);
        assert_eq!(sync.rejected_samples(), 0);

        // One microsecond past the bound: rtt_us == max_rtt_us + 1 (5_001 us) MUST be rejected.
        assert_eq!(
            sync.observe(200_000, 232_500, 232_580, 205_081),
            Err(ClockSyncReject::RttTooHigh {
                rtt_us: 5_001,
                max_rtt_us: 5_000,
            })
        );
        assert_eq!(sync.offset_us(), Some(30_000));
        assert_eq!(sync.last_rtt_us(), Some(5_000));
        assert_eq!(sync.valid_samples(), 1);
        assert_eq!(sync.rejected_samples(), 1);
    }

    // spec: wire-link / Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn causal_lower_bound_handles_asymmetry_slew_lag_post_pong_floor_and_overflow_bounds() {
        // 0. Exact integer `100 ppm` ceiling (`skew_bound_us` + `scale_interval_upper_bound_us`):
        assert_eq!(skew_bound_us(0), 0);
        assert_eq!(skew_bound_us(1), 1);
        assert_eq!(skew_bound_us(10_000), 1);
        assert_eq!(skew_bound_us(10_001), 2);
        assert_eq!(skew_bound_us(200_000), 20);
        assert_eq!(skew_bound_us(299_976), 30);
        assert_eq!(skew_bound_us(300_000), 30);
        assert_eq!(skew_bound_us(30_000_000), 3_000);
        assert_eq!(scale_interval_upper_bound_us(0), 0);
        assert_eq!(scale_interval_upper_bound_us(299_976), 300_006);
        assert_eq!(scale_interval_upper_bound_us(u64::MAX), u64::MAX);

        // 1. Asymmetric forward delay `(t1, t2, t3, t4) = (295_000, 4_200, 4_300, 299_500)`
        //    (true MCU boot at `295_000`, `true_offset = -295_000`, `rtt = 4_400`, `midpoint = -293_000`):
        let mut sync = ClockSync::default();
        let s = sync.observe(295_000, 4_200, 4_300, 299_500).unwrap();
        assert_eq!(s.offset_us, -293_000);
        assert_eq!(s.rtt_us, 4_400);
        assert_eq!(sync.sample_offset_bounds_us(), Some((-295_200, -290_800)));
        assert_eq!(sync.last_accepted_t4_us(), Some(299_500));

        // Rejected over-RTT sample (`rtt = 6_200 > 5_000`) MUST NOT advance `last_accepted_t4_us`:
        assert_eq!(
            sync.observe(320_000, 29_200, 29_300, 326_300),
            Err(ClockSyncReject::RttTooHigh {
                rtt_us: 6_200,
                max_rtt_us: DEFAULT_MAX_RTT_US,
            })
        );
        assert_eq!(sync.last_accepted_t4_us(), Some(299_500));

        // Pre-boot `294_000` (`1 ms` before MCU boot) and `295_225` (`|295_225 - 299_500| = 4_275`
        // -> `drift_guard = 25 + 1 = 26` -> `295_225 - 295_226 = -1`) MUST return `None`,
        // whereas `295_226` (`< t4 = 299_500`) translates to exact `0`!
        assert_eq!(sync.companion_to_mcu_lower_bound_us(294_000), None);
        assert_eq!(sync.companion_to_mcu_lower_bound_us(295_225), None);
        assert_eq!(sync.companion_to_mcu_lower_bound_us(295_226), Some(0));
        // At `305_000` (`|305_000 - 299_500| = 5_500` -> `drift_guard = 26`),
        // lower bound is `305_000 - 295_226 = 9_774 <= 10_000`.
        assert_eq!(sync.companion_to_mcu_lower_bound_us(305_000), Some(9_774));

        // 2. Post-Pong causal monotonicity floor (`companion_us >= t4` => `>= t3`):
        //    `(t1, t2, t3, t4) = (100, 0, 10, 110)` -> `offset = -100`, `sample_min = -100`:
        //    - `109` (`< t4 = 110`, `span = 1` -> `guard = 26`): `109 - 126 = -17 -> None`
        //    - `110` (`== t4`, `span = 0` -> `guard = 25`): floored at `t3 = 10` (`Some(10)`)
        //    - `111` (`> t4`, `span = 1` -> `guard = 26`, `111 - 126 = -15 < 10`): floored at `10`
        //    - `137` (`span = 27` -> `guard = 26`): `137 - 126 = 11 > t3 = 10` (`Some(11)`).
        let mut floor_sync = ClockSync::default();
        floor_sync.observe(100, 0, 10, 110).unwrap();
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(109), None);
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(110), Some(10));
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(111), Some(10));
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(137), Some(11));

        // `clear_lock()` resets lock, bounds, and `last_accepted_t4_us` while keeping sample counts:
        floor_sync.clear_lock();
        assert!(!floor_sync.is_locked());
        assert_eq!(floor_sync.offset_us(), None);
        assert_eq!(floor_sync.sample_offset_bounds_us(), None);
        assert_eq!(floor_sync.last_accepted_t4_us(), None);
        assert_eq!(floor_sync.last_rtt_us(), None);
        assert_eq!(floor_sync.valid_samples(), 1);

        // 3. Upward vs downward `max_slew_us` lag (`offset < sample_min` vs `sample_min < offset`):
        let mut slew_sync = ClockSync::new(5_000, 500);
        slew_sync.observe(1_000, 11_000, 11_000, 1_000).unwrap(); // offset = 10_000, min = 10_000
        // Step up to raw 12_000 (`t3 = 14_000, t4 = 2_000`): slewed `offset = 10_500 < sample_min = 12_000`
        slew_sync.observe(2_000, 14_000, 14_000, 2_000).unwrap();
        assert_eq!(slew_sync.offset_us(), Some(10_500));
        assert_eq!(slew_sync.sample_offset_bounds_us(), Some((12_000, 12_000)));
        assert_eq!(
            slew_sync.companion_to_mcu_lower_bound_us(20_000),
            Some(20_000 + 10_500 - CLOCK_DRIFT_GUARD_US - skew_bound_us(18_000))
        );
        // Step down to raw 8_000 (`t3 = 38_000, t4 = 30_000`): slewed `offset = 10_000 > sample_min = 8_000`
        slew_sync.observe(30_000, 38_000, 38_000, 30_000).unwrap();
        assert_eq!(slew_sync.offset_us(), Some(10_000));
        assert_eq!(slew_sync.sample_offset_bounds_us(), Some((8_000, 8_000)));
        assert_eq!(
            slew_sync.companion_to_mcu_lower_bound_us(40_000),
            Some(40_000 + 8_000 - CLOCK_DRIFT_GUARD_US - skew_bound_us(10_000))
        );

        // Return-delay drop (`5_000 us -> 1 us`) under `+100 ppm` MCU clock (`M(c) = floor(1.0001 * c)`):
        // sample 1 sets `offset = -2_490`; sample 2 (`sample_min = +11`) slews `offset` to `-1_990`,
        // leaving `slew_lag = 11 - (-1_990) = 2_001 us`. At `c = 135_001` (`M_s = 135_014`), shortfall
        // equals `d_rev_mcu (1) + slew_lag (2_001) + guard (25) + skew (1) + delta_sync (1) = 2_029 us`;
        // at `c == t4 = 125_001` (`M_4 = 125_013`), the `t3` floor clamps to `125_012` (`1 us` shortfall).
        let mut rtt_drop_sync = ClockSync::default();
        rtt_drop_sync
            .observe(100_000, 100_010, 100_010, 105_000)
            .unwrap();
        assert_eq!(rtt_drop_sync.offset_us(), Some(-2_490));
        rtt_drop_sync
            .observe(125_000, 125_012, 125_012, 125_001)
            .unwrap();
        assert_eq!(rtt_drop_sync.offset_us(), Some(-1_990));
        assert_eq!(rtt_drop_sync.sample_offset_bounds_us(), Some((11, 12)));
        let drop_stamp = rtt_drop_sync
            .companion_to_mcu_lower_bound_us(135_001)
            .unwrap();
        assert_eq!(drop_stamp, 132_985);
        assert!(drop_stamp <= 135_014);
        assert_eq!(135_014 - drop_stamp, 2_029);
        assert!(135_014 - drop_stamp <= 5_285);
        let t4_floor_stamp = rtt_drop_sync
            .companion_to_mcu_lower_bound_us(125_001)
            .unwrap();
        assert_eq!(t4_floor_stamp, 125_012);
        assert_eq!(125_013 - t4_floor_stamp, 1);

        // 4. Exact `100 ppm` ceiling arithmetic, `u64::MAX` saturation, and `u64::MAX` / `i64` overflow rejections:
        assert_eq!(skew_bound_us(0), 0);
        assert_eq!(skew_bound_us(1), 1);
        assert_eq!(skew_bound_us(10_000), 1);
        assert_eq!(skew_bound_us(10_001), 2);
        assert_eq!(skew_bound_us(299_976), 30);
        assert_eq!(scale_interval_upper_bound_us(0), 0);
        assert_eq!(scale_interval_upper_bound_us(299_976), 300_006);
        assert_eq!(scale_interval_upper_bound_us(u64::MAX), u64::MAX);

        let i64_max_u64 = i64::MAX as u64;
        let mut hi_sync = ClockSync::new(5_000, 500);
        hi_sync
            .observe(1_000, i64_max_u64, i64_max_u64, 1_000)
            .unwrap();
        let c_est = (((u64::MAX as u128 - (i64_max_u64 as u128 - 1_000) + 25) * 1_000_000)
            / (1_000_000 - MAX_CLOCK_SKEW_PPM as u128)) as u64;
        let max_valid_comp = ((c_est - 10)..=(c_est + 10))
            .find(|&c| hi_sync.companion_to_mcu_lower_bound_us(c) == Some(u64::MAX))
            .expect("exact u64::MAX lower-bound timestamp must exist");
        assert_eq!(
            hi_sync.companion_to_mcu_lower_bound_us(max_valid_comp),
            Some(u64::MAX)
        );
        assert_eq!(
            hi_sync.companion_to_mcu_lower_bound_us(max_valid_comp + 1),
            None
        );

        let mut ovf_sync = ClockSync::new(5_000, 500);
        // `sample_min = i64::MAX` fits, `sample_max = i64::MAX + 1` overflows `i64` (`rtt = 1 <= 5_000`):
        assert_eq!(
            ovf_sync.observe(0, i64_max_u64 + 1, i64_max_u64 + 1, 1),
            Err(ClockSyncReject::OffsetOverflow)
        );
        // `sample_max = i64::MIN` fits, `sample_min = i64::MIN - 1` underflows `i64` (`rtt = 1 <= 5_000`):
        assert_eq!(
            ovf_sync.observe(i64_max_u64 + 2, 1, 1, i64_max_u64 + 3),
            Err(ClockSyncReject::OffsetOverflow)
        );
        assert!(!ovf_sync.is_locked());
        assert_eq!(ovf_sync.rejected_samples(), 2);
    }

    // spec: wire-link / Four-timestamp ping-pong microsecond clock synchronization
    #[test]
    fn modelled_single_packet_early_expiry_shortfall_and_late_bound_hold_across_skew_signs() {
        const CONSERVATIVE_EARLY_BUDGET_US: u64 = 5_285;

        // 1. PR #65 / #72 `+80 ppm` trace (`d_fwd = 1, d_rev_mcu = 4_999`, `sync_age = 1_000_000`):
        //    true MCU at `c = 2_005_000` is `2_005_080`; stamp is `1_999_876` (`5_204 us` shortfall).
        //    Staging at `c == t4 = 1_005_000` floors at `t3 = 1_000_001` (`4_999 us` shortfall).
        let mut trace_80 = ClockSync::default();
        trace_80
            .observe(1_000_000, 1_000_001, 1_000_001, 1_005_000)
            .unwrap();
        let stamp_80 = trace_80.companion_to_mcu_lower_bound_us(2_005_000).unwrap();
        assert_eq!(stamp_80, 1_999_876);
        assert!(stamp_80 <= 2_005_080);
        assert_eq!(2_005_080 - stamp_80, 5_204);
        assert!(2_005_080 - stamp_80 <= CONSERVATIVE_EARLY_BUDGET_US);
        assert_eq!(
            trace_80.companion_to_mcu_lower_bound_us(1_005_000),
            Some(1_000_001)
        );

        // 2. Worst-case `+100 ppm` rounding trace (`M(c) = floor(1.0001 * c)`, `d_fwd = 0`,
        //    `t1 = 1_005_000`, `t2 = t3 = 1_005_100`, `t4 = 1_010_000`, `M_4 = 1_010_101` ->
        //    `d_rev_mcu = 5_001`): at `c = 2_010_000` (`M_s = 2_010_201`), shortfall equals
        //    `5_001 + 25 + 100 + 100 = 5_226 us <= 5_285 us`.
        let mut trace_pos_100 = ClockSync::default();
        trace_pos_100
            .observe(1_005_000, 1_005_100, 1_005_100, 1_010_000)
            .unwrap();
        let stamp_pos_100 = trace_pos_100
            .companion_to_mcu_lower_bound_us(2_010_000)
            .unwrap();
        assert_eq!(stamp_pos_100, 2_004_975);
        assert!(stamp_pos_100 <= 2_010_201);
        assert_eq!(2_010_201 - stamp_pos_100, 5_226);
        assert!(2_010_201 - stamp_pos_100 <= CONSERVATIVE_EARLY_BUDGET_US);

        // 3. Opposite skew sign (`-100 ppm` slow MCU, `M(c) = floor(0.9999 * c)`, `d_fwd = 5_000`,
        //    `d_rev_mcu = 0`, `t1 = 1_000_000`, `t2 = t3 = 1_004_899`, `t4 = 1_005_000`):
        //    at `c = 2_005_000` (`M_s = 2_004_799`), late-expiry upper bound still holds (`<= M_s`)
        //    with `25 us` shortfall (`0 + 25 + 100 - 100`).
        let mut trace_neg_100 = ClockSync::default();
        trace_neg_100
            .observe(1_000_000, 1_004_899, 1_004_899, 1_005_000)
            .unwrap();
        let stamp_neg_100 = trace_neg_100
            .companion_to_mcu_lower_bound_us(2_005_000)
            .unwrap();
        assert_eq!(stamp_neg_100, 2_004_774);
        assert!(stamp_neg_100 <= 2_004_799);
        assert_eq!(2_004_799 - stamp_neg_100, 25);
        assert!(2_004_799 - stamp_neg_100 <= CONSERVATIVE_EARLY_BUDGET_US);

        // 4. Caller-enforced `DEFAULT_MAX_SYNC_AGE_US` lock-reset boundary across a `60 s` gap
        //    (`M(c) = floor(1.0001 * c)`, both `rtt = 200 us`, zero turnaround, no clock step):
        //    - Without `clear_lock()` before the second observation, `offset_us` slews only
        //      `100 -> 600` across `+6_000 us` drift (`slew_lag = 5_400`), giving stamp
        //      `61_010_774` vs true MCU `61_016_301` (`5_527 us > 5_285 us`).
        //    - With `clear_lock()` before the second observation (the default trunk lock model),
        //      `offset_us` re-locks directly at `6_100` (`slew_lag = 0`), giving stamp
        //      `61_016_174` (`127 us <= 5_285 us`).
        let mut retained = ClockSync::default();
        retained
            .observe(1_000_000, 1_000_200, 1_000_200, 1_000_200)
            .unwrap();
        assert_eq!(retained.offset_us(), Some(100));
        retained
            .observe(61_000_000, 61_006_200, 61_006_200, 61_000_200)
            .unwrap();
        assert_eq!(retained.offset_us(), Some(600));
        assert_eq!(retained.sample_offset_bounds_us(), Some((6_000, 6_200)));
        let retained_stamp = retained
            .companion_to_mcu_lower_bound_us(61_010_200)
            .unwrap();
        assert_eq!(retained_stamp, 61_010_774);
        assert_eq!(61_016_301 - retained_stamp, 5_527);
        assert!(61_016_301 - retained_stamp > CONSERVATIVE_EARLY_BUDGET_US);

        let mut reset_on_gap = ClockSync::default();
        reset_on_gap
            .observe(1_000_000, 1_000_200, 1_000_200, 1_000_200)
            .unwrap();
        reset_on_gap.clear_lock();
        reset_on_gap
            .observe(61_000_000, 61_006_200, 61_006_200, 61_000_200)
            .unwrap();
        assert_eq!(reset_on_gap.offset_us(), Some(6_100));
        let reset_stamp = reset_on_gap
            .companion_to_mcu_lower_bound_us(61_010_200)
            .unwrap();
        assert_eq!(reset_stamp, 61_016_174);
        assert!(reset_stamp <= 61_016_301);
        assert_eq!(61_016_301 - reset_stamp, 127);
        assert!(61_016_301 - reset_stamp <= CONSERVATIVE_EARLY_BUDGET_US);
    }
}
