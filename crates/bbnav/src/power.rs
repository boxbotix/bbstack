// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Companion-side `ARK 12S PAB Power Module` (`TI INA238` at I²C `0x45`, `0.1 mΩ` shunt) reader
//! for `ARK Just A Pi` (CM5 Linux `/dev/i2c-1`).
//!
//! Polling policy:
//! - Runs strictly off the serial trunk executor (`tokio::task::spawn_blocking` on Linux) so I²C
//!   latency or NACKs never stall `bbwire` `ClockSync` or `CompanionCommand` delivery.
//! - Publishes [`PowerTelemetry::Unavailable`] on the first failed poll (zero error debounce) and
//!   retries on the normal poll schedule.
//! - Verifies `CONFIG`, `SHUNT_CAL`, and `ADCCONFIG` before decoding `VBUS`/`CURRENT`; after any
//!   configuration loss, restores calibration and publishes a sample only after a subsequent fresh
//!   conversion completes.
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
use tokio::time::MissedTickBehavior;

/// Default Linux I²C device wired to `ARK Just A Pi` `POWER` (Pins 3–4 `I2C1` -> `/dev/i2c-1`).
pub const DEFAULT_POWER_I2C_DEV: &str = "/dev/i2c-1";

/// Default off-trunk `INA238` poll interval (`100 ms` = `10 Hz`, `> 15x` the `6.368 ms`
/// 4-average shunt+bus conversion window so the poll after configuration always reads a fresh
/// conversion).
pub const DEFAULT_POWER_POLL_INTERVAL_US: u64 = 100_000;

/// Minimal 16-bit big-endian register bus abstraction for the TI `INA238`.
pub trait Ina238Bus {
    fn read_reg(&mut self, reg: Ina238Reg) -> io::Result<u16>;
    fn write_reg(&mut self, reg: Ina238Reg, value: u16) -> io::Result<()>;
}

/// Deterministic TI `INA238` (`ARK 12S PAB`) polling state machine.
///
/// Uses only `CONFIG`, `ADCCONFIG`, `SHUNT_CAL`, `VBUS`, `CURRENT`, `MANUFACTURER_ID`, and
/// `DEVICE_ID`. Never retains a stale sample across a failed poll or configuration loss.
#[derive(Debug, Clone, Copy)]
pub struct Ina238Monitor {
    configured: bool,
}

impl Default for Ina238Monitor {
    fn default() -> Self {
        Self::new()
    }
}

impl Ina238Monitor {
    #[must_use]
    pub const fn new() -> Self {
        Self { configured: false }
    }

    fn probe_and_configure<B: Ina238Bus>(&mut self, bus: &mut B) -> PowerTelemetry {
        let Ok(manfid) = bus.read_reg(Ina238Reg::ManufacturerId) else {
            self.configured = false;
            return PowerTelemetry::Unavailable;
        };
        let Ok(devid) = bus.read_reg(Ina238Reg::DeviceId) else {
            self.configured = false;
            return PowerTelemetry::Unavailable;
        };
        if !is_valid_ina238_identity(manfid, devid) {
            self.configured = false;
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
            self.configured = false;
            return PowerTelemetry::Unavailable;
        }
        // Do not publish pre-calibration registers; wait until the next poll tick after a fresh
        // conversion completes (`6.368 ms` << `100 ms` poll interval).
        self.configured = true;
        PowerTelemetry::Unavailable
    }

    /// Executes one poll tick against `bus`, publishing [`PowerTelemetry::Unavailable`] on the
    /// first failed poll or configuration mismatch, and returning a calibrated sample only once
    /// identity, calibration registers, and a fresh conversion are all valid.
    pub fn poll<B: Ina238Bus>(&mut self, bus: &mut B) -> PowerTelemetry {
        if !self.configured {
            return self.probe_and_configure(bus);
        }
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
            // Calibration lost (e.g. brownout reset): restore calibration and publish
            // `Unavailable` until the next poll reads a fresh post-calibration conversion.
            return self.probe_and_configure(bus);
        }
        let Ok(vbus_raw) = bus.read_reg(Ina238Reg::Vbus) else {
            return PowerTelemetry::Unavailable;
        };
        let Ok(curr_raw) = bus.read_reg(Ina238Reg::Current) else {
            return PowerTelemetry::Unavailable;
        };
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
        if reading == PowerTelemetry::Unavailable && !self.monitor.configured {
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

/// Spawns a decoupled off-trunk `ARK 12S PAB` (`INA238`) poller publishing [`PowerTelemetry`]
/// into a non-blocking [`watch::Receiver`]. On non-Linux hosts or when `dev_path` / `0x45` is
/// absent, publishes [`PowerTelemetry::Unavailable`] cleanly without failing startup.
pub(crate) fn spawn_host_power_poller(
    dev_path: impl Into<PathBuf>,
    poll_interval_us: u64,
    mut shutdown: watch::Receiver<bool>,
) -> (watch::Receiver<PowerTelemetry>, JoinHandle<()>) {
    let path = dev_path.into();
    let period = Duration::from_micros(poll_interval_us.max(10_000));
    let (tx, rx) = watch::channel(PowerTelemetry::Unavailable);
    let task = tokio::spawn(async move {
        let mut poller = Some(HostPowerPoller::new(path));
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
                    let Some(mut p) = poller.take() else {
                        break;
                    };
                    let join = tokio::task::spawn_blocking(move || {
                        let reading = p.step();
                        (p, reading)
                    }).await;
                    match join {
                        Ok((p, reading)) => {
                            poller = Some(p);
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

#[cfg(test)]
mod tests {
    use super::*;
    use bbdrv::ina238::{INA238_MANFID, PowerTelemetry};
    use std::collections::BTreeMap;

    struct MockIna238Bus {
        regs: BTreeMap<u8, u16>,
        fail_next_reads: usize,
        fail_next_writes: usize,
        always_nack: bool,
        writes_log: Vec<(Ina238Reg, u16)>,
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
                fail_next_reads: 0,
                fail_next_writes: 0,
                always_nack: false,
                writes_log: Vec::new(),
            }
        }
    }

    impl Ina238Bus for MockIna238Bus {
        fn read_reg(&mut self, reg: Ina238Reg) -> io::Result<u16> {
            if self.always_nack {
                return Err(io::Error::other("simulated sustained I2C NACK"));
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
    fn ina238_monitor_probe_configure_single_nack_sustained_nack_and_config_loss_recovery() {
        // 1. Wrong chip identity (e.g. legacy INA226 DIEID 0x2260) stays Unavailable and writes nothing.
        let mut wrong_chip = MockIna238Bus::new_ark_12s_pab(16_128, 1_600);
        wrong_chip.regs.insert(Ina238Reg::DeviceId.addr(), 0x2260);
        let mut mon_wrong = Ina238Monitor::new();
        assert_eq!(mon_wrong.poll(&mut wrong_chip), PowerTelemetry::Unavailable);
        assert!(wrong_chip.writes_log.is_empty());

        // 2. Cold boot: poll 1 probes and writes calibration (publishes Unavailable until fresh
        //    conversion); poll 2 verifies calibration and decodes literal 12S 50.4 V / +10.0 A.
        let mut bus = MockIna238Bus::new_ark_12s_pab(16_128, 1_600);
        let mut mon = Ina238Monitor::new();
        assert_eq!(mon.poll(&mut bus), PowerTelemetry::Unavailable);
        assert_eq!(
            bus.writes_log,
            vec![
                (Ina238Reg::ShuntCal, 2_048),
                (Ina238Reg::Config, 0x0010),
                (Ina238Reg::AdcConfig, 0xB941),
            ]
        );
        assert_eq!(
            mon.poll(&mut bus),
            PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(10_000),
            }
        );

        // 3. Success -> one NACK -> success: first failed poll immediately publishes Unavailable
        //    (no stale debounce), and next healthy poll recovers cleanly on the normal schedule.
        bus.fail_next_reads = 1;
        assert_eq!(mon.poll(&mut bus), PowerTelemetry::Unavailable);
        bus.regs
            .insert(Ina238Reg::Current.addr(), (-2_000i16) as u16);
        assert_eq!(
            mon.poll(&mut bus),
            PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(-12_500),
            }
        );

        // 4. Sustained NACKs publish Unavailable on every poll and retry on the normal schedule.
        bus.always_nack = true;
        for _ in 0..4 {
            assert_eq!(mon.poll(&mut bus), PowerTelemetry::Unavailable);
        }
        bus.always_nack = false;
        assert_eq!(
            mon.poll(&mut bus),
            PowerTelemetry::Sample {
                voltage_mv: 50_400,
                current_ma: Some(-12_500),
            }
        );

        // 5. Configuration loss (brownout resets SHUNT_CAL/CONFIG/ADCCONFIG to POR defaults):
        //    poll k publishes Unavailable and restores calibration WITHOUT publishing stale
        //    registers; poll k+1 publishes the fresh post-calibration conversion.
        bus.writes_log.clear();
        bus.regs.insert(Ina238Reg::Config.addr(), 0x0000);
        bus.regs.insert(Ina238Reg::ShuntCal.addr(), 0x1000);
        bus.regs.insert(Ina238Reg::Vbus.addr(), 3_552u16); // stale/pre-cal
        bus.regs.insert(Ina238Reg::Current.addr(), 0u16);
        assert_eq!(mon.poll(&mut bus), PowerTelemetry::Unavailable);
        assert_eq!(
            bus.writes_log,
            vec![
                (Ina238Reg::ShuntCal, 2_048),
                (Ina238Reg::Config, 0x0010),
                (Ina238Reg::AdcConfig, 0xB941),
            ]
        );
        // Simulate fresh conversion values now ready on next poll: 11.100 V / +1.000 A.
        bus.regs.insert(Ina238Reg::Vbus.addr(), 3_552u16);
        bus.regs.insert(Ina238Reg::Current.addr(), 160u16);
        assert_eq!(
            mon.poll(&mut bus),
            PowerTelemetry::Sample {
                voltage_mv: 11_100,
                current_ma: Some(1_000),
            }
        );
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
