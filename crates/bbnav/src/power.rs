// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Companion-side `ARK 12S PAB Power Module` (`TI INA238` at I²C `0x45`, `0.1 mΩ` shunt) reader
//! for `ARK Just A Pi` (CM5 Linux `/dev/i2c-1`).
//!
//! Polling policy:
//! - Runs strictly off the serial trunk executor (`tokio::task::spawn_blocking` on Linux) so I²C
//!   latency or NACKs never stall `bbwire` `ClockSync` or `CompanionCommand` delivery.
//! - Publishes [`PowerTelemetry::Unavailable`] on the first failed poll (zero error debounce) and
//!   retries on the normal poll schedule.
//! - Gates sampling on a conservative elapsed monotonic duration
//!   ([`ARK_12S_PAB_CONVERSION_SETTLE_US`]) after the final successful `ADCCONFIG` write on both
//!   cold start and brownout recovery so an overdue `Skip` tick cannot publish pre-calibration
//!   registers.
//! - Verifies `CONFIG`, `SHUNT_CAL`, and `ADCCONFIG` *after* reading both `VBUS` and `CURRENT`
//!   (discarding the raw pair on mismatch or any error) so a mid-read brownout reset cannot emit
//!   a mixed or uncalibrated sample.
//! - Degrades cleanly to [`PowerTelemetry::Unavailable`] on non-Linux hosts or when `/dev/i2c-1`
//!   or `0x45` is absent, without failing startup or altering `CommandMux` behavior.

use std::io;
use std::path::PathBuf;
use std::time::Duration;

use bbdrv::ina238::{
    ARK_12S_PAB_ADCCONFIG, ARK_12S_PAB_CONFIG, ARK_12S_PAB_SHUNT_CAL, Ina238Reg, PowerTelemetry,
    decode_ark_12s_pab_sample, is_expected_ark_12s_pab_config, is_valid_ina238_identity,
};
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::{Instant, MissedTickBehavior};

/// Default Linux I²C device wired to `ARK Just A Pi` `POWER` (Pins 3–4 `I2C1` -> `/dev/i2c-1`).
pub const DEFAULT_POWER_I2C_DEV: &str = "/dev/i2c-1";

/// Default off-trunk `INA238` poll interval (`100 ms` = `10 Hz`).
pub const DEFAULT_POWER_POLL_INTERVAL_US: u64 = 100_000;

/// Conservative minimum monotonic settle duration (`20 ms`) after the final successful
/// `ADCCONFIG` write before reading `VBUS`/`CURRENT`.
///
/// The configured 4-average shunt + bus conversion window is `4 * (540 + 1052) us = 6_368 us`
/// nominally (TI INA238 datasheet, pp. 14, 22–23); `20 ms` provides `> 3x` margin for internal
/// oscillator tolerance and register-latch latency while staying well below the `100 ms` poll
/// interval.
pub const ARK_12S_PAB_CONVERSION_SETTLE_US: u64 = 20_000;

const CONVERSION_SETTLE_DURATION: Duration =
    Duration::from_micros(ARK_12S_PAB_CONVERSION_SETTLE_US);

/// Minimal 16-bit big-endian register bus abstraction for the TI `INA238`.
pub trait Ina238Bus {
    fn read_reg(&mut self, reg: Ina238Reg) -> io::Result<u16>;
    fn write_reg(&mut self, reg: Ina238Reg, value: u16) -> io::Result<()>;
}

/// Deterministic TI `INA238` (`ARK 12S PAB`) polling state machine.
///
/// Uses only `CONFIG`, `ADCCONFIG`, `SHUNT_CAL`, `VBUS`, `CURRENT`, `MANUFACTURER_ID`, and
/// `DEVICE_ID`. Never retains a stale sample across a failed poll, overdue tick, or mid-read
/// configuration loss.
#[derive(Debug, Clone, Copy)]
pub struct Ina238Monitor {
    configured_at: Option<Instant>,
}

impl Default for Ina238Monitor {
    fn default() -> Self {
        Self::new()
    }
}

impl Ina238Monitor {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            configured_at: None,
        }
    }

    fn probe_and_configure<B: Ina238Bus, F: FnMut() -> Instant>(
        &mut self,
        bus: &mut B,
        now: &mut F,
    ) -> PowerTelemetry {
        // Clear any prior timestamp up front so any early error forces a fresh probe/config.
        self.configured_at = None;
        let Ok(manfid) = bus.read_reg(Ina238Reg::ManufacturerId) else {
            return PowerTelemetry::Unavailable;
        };
        let Ok(devid) = bus.read_reg(Ina238Reg::DeviceId) else {
            return PowerTelemetry::Unavailable;
        };
        if !is_valid_ina238_identity(manfid, devid) {
            return PowerTelemetry::Unavailable;
        }
        if bus
            .write_reg(Ina238Reg::ShuntCal, ARK_12S_PAB_SHUNT_CAL)
            .is_err()
            || bus
                .write_reg(Ina238Reg::Config, ARK_12S_PAB_CONFIG)
                .is_err()
            || bus
                .write_reg(Ina238Reg::AdcConfig, ARK_12S_PAB_ADCCONFIG)
                .is_err()
        {
            return PowerTelemetry::Unavailable;
        }
        // Stamp AFTER the final successful `ADCCONFIG` write completes so an overdue tick that
        // runs immediately after a slow configuration transaction still waits the full settle
        // window before trusting `VBUS`/`CURRENT`.
        self.configured_at = Some(now());
        PowerTelemetry::Unavailable
    }

    /// Executes one poll tick against `bus` using [`Instant::now`].
    pub fn poll<B: Ina238Bus>(&mut self, bus: &mut B) -> PowerTelemetry {
        self.poll_with_clock(bus, Instant::now)
    }

    /// Executes one poll tick against `bus` using a caller-supplied monotonic clock `now`,
    /// publishing [`PowerTelemetry::Unavailable`] on the first failed poll, before the post-config
    /// conversion settle window has elapsed, or on any post-read configuration mismatch.
    pub fn poll_with_clock<B: Ina238Bus, F: FnMut() -> Instant>(
        &mut self,
        bus: &mut B,
        mut now: F,
    ) -> PowerTelemetry {
        let Some(configured_at) = self.configured_at else {
            return self.probe_and_configure(bus, &mut now);
        };
        if now().saturating_duration_since(configured_at) < CONVERSION_SETTLE_DURATION {
            return PowerTelemetry::Unavailable;
        }
        // Read data registers first, then verify calibration registers immediately afterward so a
        // brownout reset before or between `VBUS` and `CURRENT` discards both words and triggers
        // recalibration instead of emitting a mixed or uncalibrated pair.
        let Ok(vbus_raw) = bus.read_reg(Ina238Reg::Vbus) else {
            return PowerTelemetry::Unavailable;
        };
        let Ok(curr_raw) = bus.read_reg(Ina238Reg::Current) else {
            return PowerTelemetry::Unavailable;
        };
        let Ok(cfg) = bus.read_reg(Ina238Reg::Config) else {
            return PowerTelemetry::Unavailable;
        };
        let Ok(shunt_cal) = bus.read_reg(Ina238Reg::ShuntCal) else {
            return PowerTelemetry::Unavailable;
        };
        let Ok(adc_cfg) = bus.read_reg(Ina238Reg::AdcConfig) else {
            return PowerTelemetry::Unavailable;
        };
        if !is_expected_ark_12s_pab_config(cfg, shunt_cal, adc_cfg) {
            return self.probe_and_configure(bus, &mut now);
        }
        decode_ark_12s_pab_sample(vbus_raw as i16, curr_raw as i16)
    }
}

#[cfg(target_os = "linux")]
mod linux_i2c {
    use super::Ina238Bus;
    use bbdrv::ina238::{
        ARK_12S_PAB_INA238_ADDR, Ina238Reg, decode_reg_u16_be, encode_reg_write_be,
    };
    use rustix::ioctl::{Ioctl, IoctlOutput, Opcode};
    use std::ffi::c_void;
    use std::fs::{File, OpenOptions};
    use std::io;
    use std::marker::PhantomData;
    use std::path::Path;

    const I2C_RDWR: Opcode = 0x0707;
    const I2C_M_RD: u16 = 0x0001;

    #[repr(C)]
    struct I2cMsg {
        addr: u16,
        flags: u16,
        len: u16,
        buf: *mut u8,
    }

    #[repr(C)]
    struct I2cRdwrIoctlData {
        msgs: *mut I2cMsg,
        nmsgs: u32,
    }

    struct I2cRdwr<'a> {
        data: I2cRdwrIoctlData,
        _marker: PhantomData<&'a mut [I2cMsg]>,
    }

    // SAFETY: Linux `I2C_RDWR` (`0x0707`) reads `data.msgs[..data.nmsgs]` and mutates buffers of
    // messages carrying `I2C_M_RD`, returning the count of transferred messages on success.
    unsafe impl Ioctl for I2cRdwr<'_> {
        type Output = IoctlOutput;
        const IS_MUTATING: bool = true;

        fn opcode(&self) -> Opcode {
            I2C_RDWR
        }

        fn as_ptr(&mut self) -> *mut c_void {
            (&raw mut self.data).cast()
        }

        unsafe fn output_from_ptr(
            out: IoctlOutput,
            _: *mut c_void,
        ) -> rustix::io::Result<Self::Output> {
            Ok(out)
        }
    }

    pub struct LinuxI2cIna238Bus {
        file: File,
        addr: u16,
    }

    impl LinuxI2cIna238Bus {
        pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
            let file = OpenOptions::new().read(true).write(true).open(path)?;
            Ok(Self {
                file,
                addr: u16::from(ARK_12S_PAB_INA238_ADDR),
            })
        }

        fn transfer(&mut self, msgs: &mut [I2cMsg]) -> io::Result<()> {
            let expected = IoctlOutput::try_from(msgs.len())
                .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "too many I2C msgs"))?;
            let nmsgs = u32::try_from(msgs.len())
                .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "too many I2C msgs"))?;
            let cmd = I2cRdwr {
                data: I2cRdwrIoctlData {
                    msgs: msgs.as_mut_ptr(),
                    nmsgs,
                },
                _marker: PhantomData,
            };
            // SAFETY: `msgs` and every referenced buffer remain live for the duration of `ioctl`.
            let transferred =
                unsafe { rustix::ioctl::ioctl(&self.file, cmd) }.map_err(io::Error::from)?;
            if transferred != expected {
                return Err(io::Error::other("short Linux I2C_RDWR transfer"));
            }
            Ok(())
        }
    }

    impl Ina238Bus for LinuxI2cIna238Bus {
        fn read_reg(&mut self, reg: Ina238Reg) -> io::Result<u16> {
            let mut reg_buf = [reg.addr()];
            let mut rx_buf = [0u8; 2];
            let mut msgs = [
                I2cMsg {
                    addr: self.addr,
                    flags: 0,
                    len: 1,
                    buf: reg_buf.as_mut_ptr(),
                },
                I2cMsg {
                    addr: self.addr,
                    flags: I2C_M_RD,
                    len: 2,
                    buf: rx_buf.as_mut_ptr(),
                },
            ];
            self.transfer(&mut msgs)?;
            Ok(decode_reg_u16_be(rx_buf))
        }

        fn write_reg(&mut self, reg: Ina238Reg, value: u16) -> io::Result<()> {
            let mut tx_buf = encode_reg_write_be(reg, value);
            let mut msgs = [I2cMsg {
                addr: self.addr,
                flags: 0,
                len: 3,
                buf: tx_buf.as_mut_ptr(),
            }];
            self.transfer(&mut msgs)
        }
    }
}

/// Executes one poll step against the OS I²C device at `path` (re-opening on demand on Linux, or
/// returning [`PowerTelemetry::Unavailable`] immediately on non-Linux hosts).
#[cfg(target_os = "linux")]
struct HostPowerPoller {
    path: PathBuf,
    bus: Option<linux_i2c::LinuxI2cIna238Bus>,
    monitor: Ina238Monitor,
}

#[cfg(target_os = "linux")]
impl HostPowerPoller {
    fn new(path: PathBuf) -> Self {
        Self {
            path,
            bus: None,
            monitor: Ina238Monitor::new(),
        }
    }

    fn step(&mut self) -> PowerTelemetry {
        if self.bus.is_none() {
            match linux_i2c::LinuxI2cIna238Bus::open(&self.path) {
                Ok(bus) => {
                    self.bus = Some(bus);
                    self.monitor = Ina238Monitor::new();
                }
                Err(_) => return PowerTelemetry::Unavailable,
            }
        }
        let Some(bus) = self.bus.as_mut() else {
            return PowerTelemetry::Unavailable;
        };
        let reading = self.monitor.poll(bus);
        if reading == PowerTelemetry::Unavailable && self.monitor.configured_at.is_none() {
            // Release descriptor if device open succeeded but I²C bus disappeared/failed probe.
            self.bus = None;
        }
        reading
    }
}

#[cfg(not(target_os = "linux"))]
struct HostPowerPoller;

#[cfg(not(target_os = "linux"))]
impl HostPowerPoller {
    fn new(_path: PathBuf) -> Self {
        Self
    }

    fn step(&mut self) -> PowerTelemetry {
        PowerTelemetry::Unavailable
    }
}

fn spawn_power_poller_with_step<F>(
    step: F,
    poll_interval_us: u64,
    mut shutdown: watch::Receiver<bool>,
) -> (watch::Receiver<PowerTelemetry>, JoinHandle<()>)
where
    F: FnMut() -> PowerTelemetry + Send + 'static,
{
    let period = Duration::from_micros(poll_interval_us.max(10_000));
    let (tx, rx) = watch::channel(PowerTelemetry::Unavailable);
    let task = tokio::spawn(async move {
        let mut poller = Some(step);
        let mut ticker = tokio::time::interval(period);
        ticker.set_missed_tick_behavior(MissedTickBehavior::Skip);

        loop {
            tokio::select! {
                biased;
                res = shutdown.changed() => {
                    if res.is_err() || *shutdown.borrow_and_update() {
                        break;
                    }
                }
                _ = ticker.tick() => {
                    let Some(mut f) = poller.take() else {
                        break;
                    };
                    let join = tokio::task::spawn_blocking(move || {
                        let reading = f();
                        (f, reading)
                    }).await;
                    match join {
                        Ok((f, reading)) => {
                            poller = Some(f);
                            tx.send_if_modified(|cur| {
                                if *cur != reading {
                                    *cur = reading;
                                    true
                                } else {
                                    false
                                }
                            });
                        }
                        Err(_) => {
                            let _ = tx.send(PowerTelemetry::Unavailable);
                            break;
                        }
                    }
                }
            }
        }
    });
    (rx, task)
}

/// Spawns a decoupled off-trunk `ARK 12S PAB` (`INA238`) poller publishing [`PowerTelemetry`]
/// into a non-blocking [`watch::Receiver`]. On non-Linux hosts or when `dev_path` / `0x45` is
/// absent, publishes [`PowerTelemetry::Unavailable`] cleanly without failing startup.
pub(crate) fn spawn_host_power_poller(
    dev_path: impl Into<PathBuf>,
    poll_interval_us: u64,
    shutdown: watch::Receiver<bool>,
) -> (watch::Receiver<PowerTelemetry>, JoinHandle<()>) {
    let mut poller = HostPowerPoller::new(dev_path.into());
    spawn_power_poller_with_step(move || poller.step(), poll_interval_us, shutdown)
}

#[cfg(test)]
mod tests {
    use super::*;
    use bbdrv::ina238::{INA238_MANFID, PowerTelemetry};
    use std::cell::Cell;
    use std::collections::BTreeMap;
    use std::sync::{Arc, Mutex};

    struct MockIna238Bus {
        regs: BTreeMap<u8, u16>,
        fail_read_reg: Option<Ina238Reg>,
        fail_write_reg: Option<Ina238Reg>,
        fail_next_reads: usize,
        fail_next_writes: usize,
        always_nack: bool,
        reset_before_read: Option<Ina238Reg>,
        writes_log: Vec<(Ina238Reg, u16)>,
        read_log: Vec<Ina238Reg>,
    }

    impl MockIna238Bus {
        fn new_ark_12s_pab(vbus_raw: i16, current_raw: i16) -> Self {
            let mut regs = BTreeMap::new();
            // Power-on reset defaults per TI INA238 datasheet:
            regs.insert(Ina238Reg::Config.addr(), 0x0000);
            regs.insert(Ina238Reg::AdcConfig.addr(), 0xFB68);
            regs.insert(Ina238Reg::ShuntCal.addr(), 0x1000);
            regs.insert(Ina238Reg::Vbus.addr(), vbus_raw as u16);
            regs.insert(Ina238Reg::Current.addr(), current_raw as u16);
            regs.insert(Ina238Reg::ManufacturerId.addr(), INA238_MANFID);
            regs.insert(Ina238Reg::DeviceId.addr(), 0x2381);
            Self {
                regs,
                fail_read_reg: None,
                fail_write_reg: None,
                fail_next_reads: 0,
                fail_next_writes: 0,
                always_nack: false,
                reset_before_read: None,
                writes_log: Vec::new(),
                read_log: Vec::new(),
            }
        }

        fn apply_por_reset(&mut self) {
            self.regs.insert(Ina238Reg::Config.addr(), 0x0000);
            self.regs.insert(Ina238Reg::AdcConfig.addr(), 0xFB68);
            self.regs.insert(Ina238Reg::ShuntCal.addr(), 0x1000);
            self.regs.insert(Ina238Reg::Vbus.addr(), 0u16);
            self.regs.insert(Ina238Reg::Current.addr(), 0u16);
        }
    }

    impl Ina238Bus for MockIna238Bus {
        fn read_reg(&mut self, reg: Ina238Reg) -> io::Result<u16> {
            self.read_log.push(reg);
            if self.reset_before_read == Some(reg) {
                self.reset_before_read = None;
                self.apply_por_reset();
            }
            if self.always_nack {
                return Err(io::Error::other("simulated sustained I2C NACK"));
            }
            if self.fail_read_reg == Some(reg) {
                self.fail_read_reg = None;
                return Err(io::Error::other("simulated targeted read NACK"));
            }
            if self.fail_next_reads > 0 {
                self.fail_next_reads -= 1;
                return Err(io::Error::other("simulated single I2C NACK"));
            }
            Ok(*self.regs.get(&reg.addr()).unwrap_or(&0))
        }

        fn write_reg(&mut self, reg: Ina238Reg, value: u16) -> io::Result<()> {
            if self.always_nack {
                return Err(io::Error::other("simulated sustained I2C NACK"));
            }
            if self.fail_write_reg == Some(reg) {
                self.fail_write_reg = None;
                return Err(io::Error::other("simulated targeted write NACK"));
            }
            if self.fail_next_writes > 0 {
                self.fail_next_writes -= 1;
                return Err(io::Error::other("simulated single I2C write NACK"));
            }
            self.writes_log.push((reg, value));
            self.regs.insert(reg.addr(), value);
            Ok(())
        }
    }

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[test]
    fn ina238_monitor_probe_settle_window_nacks_and_mid_read_reset_recovery() {
        let base = Instant::now();
        let now_us = Cell::new(0u64);
        let clock = || base + Duration::from_micros(now_us.get());

        // 1. Wrong chip identity (e.g. legacy INA226 DIEID 0x2260) stays Unavailable and writes nothing.
        let mut wrong_chip = MockIna238Bus::new_ark_12s_pab(16_128, 1_600);
        wrong_chip.regs.insert(Ina238Reg::DeviceId.addr(), 0x2260);
        let mut mon_wrong = Ina238Monitor::new();
        assert_eq!(
            mon_wrong.poll_with_clock(&mut wrong_chip, clock),
            PowerTelemetry::Unavailable
        );
        assert!(wrong_chip.writes_log.is_empty());

        // 2. Cold boot: poll 1 probes and writes calibration (publishes Unavailable). An immediate
        //    tick at 0 ns and one at settle-1 us must stay Unavailable even with stale/pre-cal
        //    registers present; only at >= ARK_12S_PAB_CONVERSION_SETTLE_US do distinct fresh
        //    values publish.
        let mut bus = MockIna238Bus::new_ark_12s_pab(3_552, 0);
        let mut mon = Ina238Monitor::new();
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Unavailable
        );
        assert_eq!(
            bus.writes_log,
            vec![
                (Ina238Reg::ShuntCal, 2_048),
                (Ina238Reg::Config, 0x0010),
                (Ina238Reg::AdcConfig, 0xB941),
            ]
        );
        // Immediate 0 ns tick and boundary (settle - 1 us) stay Unavailable without reading stale data.
        bus.read_log.clear();
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Unavailable
        );
        now_us.set(ARK_12S_PAB_CONVERSION_SETTLE_US - 1);
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Unavailable
        );
        assert!(
            bus.read_log.is_empty(),
            "settle gate must skip stale register reads before conversion window elapses"
        );

        // Fresh post-calibration conversion arrives at exact settle boundary (12S 50.4 V / +10.0 A).
        bus.regs.insert(Ina238Reg::Vbus.addr(), 16_128u16);
        bus.regs.insert(Ina238Reg::Current.addr(), 1_600u16);
        now_us.set(ARK_12S_PAB_CONVERSION_SETTLE_US);
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(10_000),
            }
        );

        // 3. Success -> one NACK -> success across every sampling read register (VBUS, CURRENT,
        //    CONFIG, SHUNT_CAL, ADCCONFIG): each returns Unavailable immediately and recovers on
        //    the next healthy poll.
        for &target_reg in &[
            Ina238Reg::Vbus,
            Ina238Reg::Current,
            Ina238Reg::Config,
            Ina238Reg::ShuntCal,
            Ina238Reg::AdcConfig,
        ] {
            now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
            bus.fail_read_reg = Some(target_reg);
            assert_eq!(
                mon.poll_with_clock(&mut bus, clock),
                PowerTelemetry::Unavailable,
                "single NACK on {target_reg:?} must publish Unavailable immediately"
            );
            now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
            bus.regs
                .insert(Ina238Reg::Current.addr(), (-2_000i16) as u16);
            assert_eq!(
                mon.poll_with_clock(&mut bus, clock),
                PowerTelemetry::Sample {
                    voltage_mv: 50_400,
                    current_ma: Some(-12_500),
                }
            );
        }

        // 4. Sustained NACKs publish Unavailable on every poll and retry on the normal schedule.
        bus.always_nack = true;
        for _ in 0..4 {
            now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
            assert_eq!(
                mon.poll_with_clock(&mut bus, clock),
                PowerTelemetry::Unavailable
            );
        }
        bus.always_nack = false;
        now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(-12_500),
            }
        );

        // 5. Mid-read brownout reset before VBUS and before CURRENT: post-read calibration check
        //    must discard the mixed/uncalibrated pair, recalibrate, stay Unavailable until the
        //    conversion window elapses, and then publish distinct fresh post-calibration values.
        for &(trigger_reg, fresh_vbus, fresh_curr, expected_mv, expected_ma) in &[
            (Ina238Reg::Current, 3_552i16, 160i16, 11_100u32, 1_000i32),
            (Ina238Reg::Vbus, 24_000i16, 16_000i16, 75_000u32, 100_000i32),
        ] {
            bus.writes_log.clear();
            bus.reset_before_read = Some(trigger_reg);
            now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
            assert_eq!(
                mon.poll_with_clock(&mut bus, clock),
                PowerTelemetry::Unavailable,
                "mid-read reset before {trigger_reg:?} must discard raw words and publish Unavailable"
            );
            assert_eq!(
                bus.writes_log,
                vec![
                    (Ina238Reg::ShuntCal, 2_048),
                    (Ina238Reg::Config, 0x0010),
                    (Ina238Reg::AdcConfig, 0xB941),
                ]
            );
            // Immediate poll at 0 ns and settle-1 us must NOT publish stale/POR 0 V / 0 A.
            assert_eq!(
                mon.poll_with_clock(&mut bus, clock),
                PowerTelemetry::Unavailable
            );
            now_us.set(now_us.get() + ARK_12S_PAB_CONVERSION_SETTLE_US - 1);
            assert_eq!(
                mon.poll_with_clock(&mut bus, clock),
                PowerTelemetry::Unavailable
            );
            // Distinct fresh conversion values ready at settle boundary.
            bus.regs.insert(Ina238Reg::Vbus.addr(), fresh_vbus as u16);
            bus.regs
                .insert(Ina238Reg::Current.addr(), fresh_curr as u16);
            now_us.set(now_us.get() + 1);
            assert_eq!(
                mon.poll_with_clock(&mut bus, clock),
                PowerTelemetry::Sample {
                    voltage_mv: expected_mv,
                    current_ma: Some(expected_ma),
                }
            );
        }

        // 6. Probe read NACKs (ManufacturerId, DeviceId) and configuration write NACKs (ShuntCal,
        //    Config, AdcConfig via fail_write_reg and fail_next_writes) keep monitor unconfigured
        //    and Unavailable until a clean full configuration + settle window completes.
        for &probe_read_reg in &[Ina238Reg::ManufacturerId, Ina238Reg::DeviceId] {
            let mut b = MockIna238Bus::new_ark_12s_pab(16_128, 1_600);
            b.fail_read_reg = Some(probe_read_reg);
            let mut m = Ina238Monitor::new();
            assert_eq!(
                m.poll_with_clock(&mut b, clock),
                PowerTelemetry::Unavailable
            );
            assert!(b.writes_log.is_empty());
            // Next poll configures cleanly, then publishes after settle window.
            assert_eq!(
                m.poll_with_clock(&mut b, clock),
                PowerTelemetry::Unavailable
            );
            assert_eq!(b.writes_log.len(), 3);
            now_us.set(now_us.get() + ARK_12S_PAB_CONVERSION_SETTLE_US);
            assert_eq!(
                m.poll_with_clock(&mut b, clock),
                PowerTelemetry::Sample {
                    voltage_mv: 50_400,
                    current_ma: Some(10_000),
                }
            );
        }

        for &cfg_write_reg in &[Ina238Reg::ShuntCal, Ina238Reg::Config, Ina238Reg::AdcConfig] {
            let mut b = MockIna238Bus::new_ark_12s_pab(16_128, 1_600);
            b.fail_write_reg = Some(cfg_write_reg);
            let mut m = Ina238Monitor::new();
            assert_eq!(
                m.poll_with_clock(&mut b, clock),
                PowerTelemetry::Unavailable
            );
            // Still unconfigured: advancing past settle window without succeeding must re-probe,
            // NOT sample uncalibrated registers.
            now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
            assert_eq!(
                m.poll_with_clock(&mut b, clock),
                PowerTelemetry::Unavailable
            );
            now_us.set(now_us.get() + ARK_12S_PAB_CONVERSION_SETTLE_US);
            assert_eq!(
                m.poll_with_clock(&mut b, clock),
                PowerTelemetry::Sample {
                    voltage_mv: 50_400,
                    current_ma: Some(10_000),
                }
            );
        }

        // Also exercise fail_next_writes counter directly on brownout recalibration failure.
        bus.apply_por_reset();
        bus.fail_next_writes = 1;
        now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Unavailable
        );
        // Because recalibration write failed, next poll must reconfigure (and still return
        // Unavailable) rather than reading pre-cal registers.
        bus.regs.insert(Ina238Reg::Vbus.addr(), 3_552u16);
        bus.regs.insert(Ina238Reg::Current.addr(), 160u16);
        now_us.set(now_us.get() + DEFAULT_POWER_POLL_INTERVAL_US);
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Unavailable
        );
        now_us.set(now_us.get() + ARK_12S_PAB_CONVERSION_SETTLE_US);
        assert_eq!(
            mon.poll_with_clock(&mut bus, clock),
            PowerTelemetry::Sample {
                voltage_mv: 11_100,
                current_ma: Some(1_000),
            }
        );
    }

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[tokio::test(start_paused = true)]
    async fn overdue_skip_tick_after_slow_config_or_recovery_never_publishes_pre_cal_sample() {
        struct SlowConfigMockBus {
            inner: MockIna238Bus,
            pause_on_adc_write: Option<(
                std::sync::mpsc::SyncSender<()>,
                std::sync::mpsc::Receiver<()>,
            )>,
            polls_seen: usize,
        }

        impl Ina238Bus for SlowConfigMockBus {
            fn read_reg(&mut self, reg: Ina238Reg) -> io::Result<u16> {
                self.inner.read_reg(reg)
            }

            fn write_reg(&mut self, reg: Ina238Reg, value: u16) -> io::Result<()> {
                if reg == Ina238Reg::AdcConfig
                    && let Some((entered_tx, release_rx)) = self.pause_on_adc_write.take()
                {
                    let _ = entered_tx.send(());
                    let _ = release_rx.recv();
                }
                self.inner.write_reg(reg, value)
            }
        }

        let (entered_tx1, entered_rx1) = std::sync::mpsc::sync_channel(1);
        let (release_tx1, release_rx1) = std::sync::mpsc::sync_channel(1);
        let shared = Arc::new(Mutex::new((
            SlowConfigMockBus {
                // Pre-calibration registers hold distinct stale values (11.100 V / 0 mA).
                inner: MockIna238Bus::new_ark_12s_pab(3_552, 0),
                pause_on_adc_write: Some((entered_tx1, release_rx1)),
                polls_seen: 0,
            },
            Ina238Monitor::new(),
        )));

        let step_shared = Arc::clone(&shared);
        let (stop_tx, stop_rx) = watch::channel(false);
        let (mut rx, task) = spawn_power_poller_with_step(
            move || {
                let mut guard = step_shared.lock().unwrap();
                guard.0.polls_seen += 1;
                let (bus, mon) = &mut *guard;
                mon.poll(bus)
            },
            DEFAULT_POWER_POLL_INTERVAL_US,
            stop_rx,
        );

        // Cold start: wait for tick 1 to enter the final ADCCONFIG write, advance paused Tokio time
        // by 101 ms (> 100 ms poll interval) so Skip makes tick 2 overdue at 0 ns elapsed, then
        // complete the write.
        tokio::task::spawn_blocking(move || entered_rx1.recv().unwrap())
            .await
            .unwrap();
        tokio::time::advance(Duration::from_millis(101)).await;
        release_tx1.send(()).unwrap();

        // Wait until the immediate overdue Skip tick (polls_seen >= 2) has run at 0 ns elapsed.
        while shared.lock().unwrap().0.polls_seen < 2 {
            tokio::task::yield_now().await;
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(
            *rx.borrow(),
            PowerTelemetry::Unavailable,
            "immediate overdue Skip tick at 0 ns after cold-start ADCCONFIG write must stay Unavailable"
        );

        // Now install distinct fresh post-calibration values (50.400 V / +10.000 A) and advance
        // one normal 100 ms interval (> 20 ms conversion settle window).
        {
            let mut guard = shared.lock().unwrap();
            guard.0.inner.regs.insert(Ina238Reg::Vbus.addr(), 16_128u16);
            guard
                .0
                .inner
                .regs
                .insert(Ina238Reg::Current.addr(), 1_600u16);
        }
        tokio::time::advance(Duration::from_micros(DEFAULT_POWER_POLL_INTERVAL_US)).await;
        rx.changed().await.unwrap();
        assert_eq!(
            *rx.borrow_and_update(),
            PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(10_000),
            }
        );

        // Recovery path: simulate brownout reset (re-leaving distinct stale 11.100 V / 0 mA) and a
        // 101 ms slow recalibration write so the next Skip tick fires immediately at 0 ns elapsed.
        let (entered_tx2, entered_rx2) = std::sync::mpsc::sync_channel(1);
        let (release_tx2, release_rx2) = std::sync::mpsc::sync_channel(1);
        let polls_before_recovery = {
            let mut guard = shared.lock().unwrap();
            guard.0.inner.apply_por_reset();
            guard.0.inner.regs.insert(Ina238Reg::Vbus.addr(), 3_552u16);
            guard.0.pause_on_adc_write = Some((entered_tx2, release_rx2));
            guard.0.polls_seen
        };

        tokio::time::advance(Duration::from_micros(DEFAULT_POWER_POLL_INTERVAL_US)).await;
        tokio::task::spawn_blocking(move || entered_rx2.recv().unwrap())
            .await
            .unwrap();
        tokio::time::advance(Duration::from_millis(101)).await;
        release_tx2.send(()).unwrap();

        rx.changed().await.unwrap();
        assert_eq!(*rx.borrow_and_update(), PowerTelemetry::Unavailable);

        while shared.lock().unwrap().0.polls_seen < polls_before_recovery + 2 {
            tokio::task::yield_now().await;
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(
            *rx.borrow(),
            PowerTelemetry::Unavailable,
            "immediate overdue Skip tick at 0 ns after brownout recalibration must stay Unavailable"
        );

        // Install distinct fresh post-recovery values (24.000 V / -6.250 A) and advance one normal
        // poll interval (> 20 ms conversion window).
        {
            let mut guard = shared.lock().unwrap();
            guard.0.inner.regs.insert(Ina238Reg::Vbus.addr(), 7_680u16);
            guard
                .0
                .inner
                .regs
                .insert(Ina238Reg::Current.addr(), (-1_000i16) as u16);
        }
        tokio::time::advance(Duration::from_micros(DEFAULT_POWER_POLL_INTERVAL_US)).await;
        rx.changed().await.unwrap();
        assert_eq!(
            *rx.borrow_and_update(),
            PowerTelemetry::Sample {
                voltage_mv: 24_000,
                current_ma: Some(-6_250),
            }
        );

        let _ = stop_tx.send(true);
        task.await.expect("power poller shuts down cleanly");
    }

    // spec: wire-link / Companion-side `ARK 12S PAB` (`INA238`) power telemetry on trunk health and SITL
    #[tokio::test]
    async fn absent_i2c_device_poller_starts_cleanly_and_reports_unavailable() {
        let (stop_tx, stop_rx) = watch::channel(false);
        let (rx, task) = spawn_host_power_poller("/dev/bbnav-nonexistent-i2c-99", 10_000, stop_rx);
        tokio::time::sleep(Duration::from_millis(30)).await;
        assert_eq!(*rx.borrow(), PowerTelemetry::Unavailable);
        let _ = stop_tx.send(true);
        task.await.expect("power poller shuts down cleanly");
    }
}
