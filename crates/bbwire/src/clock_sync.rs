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
