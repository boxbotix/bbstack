// SPDX-License-Identifier: Apache-2.0 OR MIT

/// Default maximum round-trip delay (`5_000 us` = 5 ms) accepted for UART ping-pong clock sync.
pub const DEFAULT_MAX_RTT_US: u64 = 5_000;

/// Default maximum per-sample clock offset step (`500 us`) applied after initial lock.
pub const DEFAULT_MAX_SLEW_US: u64 = 500;

/// Conservative oscillator-drift margin (`25 us`: `10x` the `2.5 us` `±50 ppm` differential
/// crystal drift across a `25 ms` `40 Hz` `Ping` interval, and `>= 20 us` across a `200 ms`
/// session window) subtracted from causal clock-offset lower bounds.
pub const CLOCK_DRIFT_GUARD_US: u64 = 25;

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
// shortcut: steps offset without crystal PPM rate-tracking, upgrade if Ping cadence drops below 1 Hz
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
    /// lower-bound MCU monotonic timestamp (`companion_us + min(offset_us, t3 - t4) - CLOCK_DRIFT_GUARD_US`,
    /// floored at `t3_mcu_tx_us` when `companion_us >= t4_companion_rx_us` because `Pong` receipt
    /// at `t4` causally follows `Pong` transmission at MCU uptime `t3 >= 0`), returning `None` if
    /// unlocked, if the lower-bound MCU timestamp is negative (precedes or cannot be causally
    /// separated from the MCU boot epoch), or if it overflows `u64`.
    pub fn companion_to_mcu_lower_bound_us(&self, companion_us: u64) -> Option<u64> {
        let offset = self.offset_us?;
        let (sample_min, _sample_max) = self.sample_offset_bounds_us?;
        let (last_t3_us, last_t4_us) = self.last_pong_t3_t4_us?;
        let lower_offset = i128::from(offset.min(sample_min)) - i128::from(CLOCK_DRIFT_GUARD_US);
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
        // 1. Asymmetric forward delay `(t1, t2, t3, t4) = (295_000, 4_200, 4_300, 299_500)`
        //    (true MCU boot at `295_000`, `true_offset = -295_000`, `rtt = 4_400`, `midpoint = -293_000`):
        let mut sync = ClockSync::default();
        let s = sync.observe(295_000, 4_200, 4_300, 299_500).unwrap();
        assert_eq!(s.offset_us, -293_000);
        assert_eq!(s.rtt_us, 4_400);
        assert_eq!(sync.sample_offset_bounds_us(), Some((-295_200, -290_800)));

        // Pre-boot `294_000` (`1 ms` before MCU boot) and `295_224` (`< 295_225` lower bound)
        // MUST return `None`, whereas `295_225` (`< t4 = 299_500`) translates to exact `0`!
        assert_eq!(sync.companion_to_mcu_lower_bound_us(294_000), None);
        assert_eq!(sync.companion_to_mcu_lower_bound_us(295_224), None);
        assert_eq!(sync.companion_to_mcu_lower_bound_us(295_225), Some(0));
        // At `305_000` (true MCU `10_000`), lower bound is `305_000 - 295_225 = 9_775 <= 10_000`.
        assert_eq!(sync.companion_to_mcu_lower_bound_us(305_000), Some(9_775));

        // 2. Post-Pong causal monotonicity floor (`companion_us >= t4` => `>= t3`):
        //    `(t1, t2, t3, t4) = (100, 0, 10, 110)` -> `offset = -100`, `sample_min = -100`,
        //    `lower_offset = -125`:
        //    - `109` (`< t4 = 110`): `109 - 125 = -16 -> None`
        //    - `110` (`== t4`): floored at `t3 = 10` (`Some(10)`)
        //    - `111` (`> t4`, still `111 - 125 = -14 < 10`): floored at `t3 = 10` (`Some(10)`)
        //    - `136`: `136 - 125 = 11 > t3 = 10` (`Some(11)`).
        let mut floor_sync = ClockSync::default();
        floor_sync.observe(100, 0, 10, 110).unwrap();
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(109), None);
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(110), Some(10));
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(111), Some(10));
        assert_eq!(floor_sync.companion_to_mcu_lower_bound_us(136), Some(11));

        // 3. Upward vs downward `max_slew_us` lag (`offset < sample_min` vs `sample_min < offset`):
        let mut slew_sync = ClockSync::new(5_000, 500);
        slew_sync.observe(1_000, 11_000, 11_000, 1_000).unwrap(); // offset = 10_000, min = 10_000
        // Step up to raw 12_000 (`t3 = 14_000, t4 = 2_000`): slewed `offset = 10_500 < sample_min = 12_000`
        slew_sync.observe(2_000, 14_000, 14_000, 2_000).unwrap();
        assert_eq!(slew_sync.offset_us(), Some(10_500));
        assert_eq!(slew_sync.sample_offset_bounds_us(), Some((12_000, 12_000)));
        assert_eq!(
            slew_sync.companion_to_mcu_lower_bound_us(20_000),
            Some(20_000 + 10_500 - CLOCK_DRIFT_GUARD_US)
        );
        // Step down to raw 8_000 (`t3 = 38_000, t4 = 30_000`): slewed `offset = 10_000 > sample_min = 8_000`
        slew_sync.observe(30_000, 38_000, 38_000, 30_000).unwrap();
        assert_eq!(slew_sync.offset_us(), Some(10_000));
        assert_eq!(slew_sync.sample_offset_bounds_us(), Some((8_000, 8_000)));
        assert_eq!(
            slew_sync.companion_to_mcu_lower_bound_us(40_000),
            Some(40_000 + 8_000 - CLOCK_DRIFT_GUARD_US)
        );

        // 4. `u64::MAX` upper overflow and `i64` causal bound overflow rejections:
        assert_eq!(
            slew_sync.companion_to_mcu_lower_bound_us(u64::MAX - 8_000 + CLOCK_DRIFT_GUARD_US),
            Some(u64::MAX)
        );
        assert_eq!(
            slew_sync.companion_to_mcu_lower_bound_us(u64::MAX - 8_000 + CLOCK_DRIFT_GUARD_US + 1),
            None
        );

        let mut ovf_sync = ClockSync::new(5_000, 500);
        // `sample_min = i64::MAX` fits, `sample_max = i64::MAX + 1` overflows `i64` (`rtt = 1 <= 5_000`):
        let i64_max_u64 = i64::MAX as u64;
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
}
