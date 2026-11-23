// SPDX-License-Identifier: Apache-2.0 OR MIT

/// Default maximum round-trip delay (`5_000 us` = 5 ms) accepted for UART ping-pong clock sync.
pub const DEFAULT_MAX_RTT_US: u64 = 5_000;

/// Default maximum per-sample clock offset step (`500 us`) applied after initial lock.
pub const DEFAULT_MAX_SLEW_US: u64 = 500;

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
/// Computes exact integer microsecond round-trip delay and clock offset:
/// - `rtt_us = (t4 - t1) - (t3 - t2)`
/// - `raw_offset_us = ((t2 - t1) + (t3 - t4)) / 2`
///
/// Rejects scheduling spikes (`rtt_us > max_rtt_us`) and bounds post-lock updates
/// to `±max_slew_us` per sample.
// shortcut: steps offset without crystal PPM rate-tracking, upgrade if Ping cadence drops below 1 Hz
#[derive(Debug, Clone, Copy)]
pub struct ClockSync {
    max_rtt_us: u64,
    max_slew_us: u64,
    offset_us: Option<i64>,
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

        let raw_offset_i128 = ((t2 - t1) + (t3 - t4)) / 2;
        let Ok(raw_offset) = i64::try_from(raw_offset_i128) else {
            self.rejected_samples = self.rejected_samples.saturating_add(1);
            return Err(ClockSyncReject::OffsetOverflow);
        };

        let next_offset = match self.offset_us {
            None => raw_offset,
            Some(prev) => {
                let delta = i128::from(raw_offset) - i128::from(prev);
                let slew_limit = i128::from(self.max_slew_us);
                let clamped_delta = delta.clamp(-slew_limit, slew_limit);
                let Ok(slewed) = i64::try_from(i128::from(prev) + clamped_delta) else {
                    self.rejected_samples = self.rejected_samples.saturating_add(1);
                    return Err(ClockSyncReject::OffsetOverflow);
                };
                slewed
            }
        };

        self.offset_us = Some(next_offset);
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
}
