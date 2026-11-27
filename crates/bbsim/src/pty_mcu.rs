// SPDX-License-Identifier: Apache-2.0 OR MIT

//! `bbsim mcu --pty`: [`VirtualReflexNode`] on a pseudo-terminal so the unchanged
//! `bbnav trunk --serial-port <path>` binary can attach to it.

use std::io::{self, ErrorKind, Read, Write};
use std::time::{Duration, Instant};

use bbwire::VehicleDomain;
use mio_serial::{SerialPort, SerialStream};

use crate::{SitlConfig, VirtualReflexNode};

/// Reflex loop period, as on the board.
pub const TICK_US: u64 = 1_000;

/// Byte counts from one [`pty_tick`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct TickIo {
    pub rx: usize,
    pub tx_written: usize,
    pub tx_dropped: usize,
}

/// Runs one 1 kHz tick over a non-blocking byte pipe (the pty master): feeds every available
/// byte to the node, steps it, then writes its outbound frames. When the pipe is full the rest of
/// this tick's bytes are dropped, as a UART with nobody listening would shift them out and lose
/// them; the companion's COBS decoder resynchronizes on the next delimiter.
pub fn pty_tick<P: Read + Write>(
    node: &mut VirtualReflexNode,
    pipe: &mut P,
    now_us: u64,
    rx_buf: &mut [u8],
    tx_buf: &mut Vec<u8>,
) -> io::Result<TickIo> {
    let mut io_counts = TickIo::default();
    loop {
        match pipe.read(rx_buf) {
            Ok(0) => break,
            Ok(n) => {
                io_counts.rx += n;
                node.feed_companion_bytes(now_us, &rx_buf[..n]);
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => break,
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }

    node.step_1khz(now_us);

    tx_buf.clear();
    node.poll_companion_tx(now_us, tx_buf);
    while io_counts.tx_written < tx_buf.len() {
        match pipe.write(&tx_buf[io_counts.tx_written..]) {
            Ok(0) => break,
            Ok(n) => io_counts.tx_written += n,
            Err(e) if e.kind() == ErrorKind::WouldBlock => break,
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    io_counts.tx_dropped = tx_buf.len() - io_counts.tx_written;
    Ok(io_counts)
}

/// Opens a pty pair, prints `pty: <slave path>` to `out`, and drives a physics-coupled
/// [`VirtualReflexNode`] at wall-clock 1 kHz until an I/O error (normally until `SIGINT`).
///
/// The slave stays open for the process lifetime so the pty survives companion restarts. No RC
/// is fed, so the simulated vehicle stays disarmed under the board's failsafe authority.
pub fn run_pty_mcu<W: Write>(domain: VehicleDomain, out: &mut W) -> io::Result<()> {
    let (mut master, slave) = SerialStream::pair().map_err(io::Error::other)?;
    let path = slave
        .name()
        .ok_or_else(|| io::Error::other("pty slave has no device path"))?;
    writeln!(out, "pty: {path}")?;
    out.flush()?;

    let mut node = VirtualReflexNode::with_physics(domain, SitlConfig::default());
    let mut rx_buf = [0u8; 512];
    let mut tx_buf = Vec::new();
    let tick = Duration::from_micros(TICK_US);
    let boot = Instant::now();
    let mut deadline = boot;
    loop {
        deadline += tick;
        let now = Instant::now();
        if let Some(wait) = deadline.checked_duration_since(now) {
            std::thread::sleep(wait);
        } else if now.duration_since(deadline) > tick {
            // Skip missed ticks rather than burst through them; the node steps on measured dt.
            deadline = now;
        }
        let now_us = u64::try_from(boot.elapsed().as_micros()).unwrap_or(u64::MAX);
        pty_tick(&mut node, &mut master, now_us, &mut rx_buf, &mut tx_buf)?;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bbwire::MAX_WIRE_FRAME_LEN;
    use bbwire::{CompanionFrame, McuFrame, McuFrameDecoder, PingFrame, encode_companion_frame};

    // spec: sitl-physics / Pseudo-terminal simulated MCU for the unchanged companion trunk binary
    #[test]
    fn pty_tick_drops_tx_instead_of_waiting_when_nobody_reads_the_slave() {
        // The ticks run on a worker: each unread tick must return within 100 ms, and the outer
        // deadline turns a tick that never returns into a failure instead of a hung test.
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let (mut master, _slave) = SerialStream::pair().unwrap();
            let mut node =
                VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
            let mut rx_buf = [0u8; 512];
            let mut tx_buf = Vec::new();
            let (mut written, mut dropped) = (0usize, 0usize);
            // 2 s of simulated ticks: 500 telemetry frames, far more than any pty input queue holds.
            for tick in 1..=2_000u64 {
                let started = Instant::now();
                let io_counts = pty_tick(
                    &mut node,
                    &mut master,
                    tick * TICK_US,
                    &mut rx_buf,
                    &mut tx_buf,
                )
                .unwrap();
                // A finite stall on one unread tick fails here; 100 ms only absorbs a slow CI host.
                let elapsed = started.elapsed();
                if elapsed >= Duration::from_millis(100) {
                    let _ = done_tx.send(Err(format!("tick {tick} waited {elapsed:?}")));
                    return;
                }
                written += io_counts.tx_written;
                dropped += io_counts.tx_dropped;
            }
            let _ = done_tx.send(Ok((written, dropped)));
        });
        // A tick that never returns fails here instead of hanging the test.
        let (written, dropped) = done_rx
            .recv_timeout(Duration::from_secs(10))
            .expect("pty_tick waited on a full pty: 2,000 ticks did not finish within 10 s")
            .unwrap_or_else(|stall| panic!("{stall}"));
        assert!(written > 0, "nothing reached the pty");
        assert!(
            dropped > 0,
            "the pty never filled, so the drop path was not reached"
        );
    }

    // spec: sitl-physics / Pseudo-terminal simulated MCU for the unchanged companion trunk binary
    #[test]
    fn pty_tick_answers_a_ping_written_to_the_slave_with_its_pong() {
        let (mut master, mut slave) = SerialStream::pair().unwrap();
        let mut node = VirtualReflexNode::with_physics(VehicleDomain::Rover, SitlConfig::default());
        let mut rx_buf = [0u8; 512];
        let mut tx_buf = Vec::new();
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let ping = CompanionFrame::Ping(PingFrame {
            ping_seq: 0x1234_5678,
            t1_companion_tx_us: 777_000,
        });
        slave
            .write_all(encode_companion_frame(&ping, &mut wire).unwrap())
            .unwrap();

        let mut decoder = McuFrameDecoder::<512>::new();
        let mut slave_buf = [0u8; 512];
        let mut pong = None;
        for tick in 1..=50u64 {
            pty_tick(
                &mut node,
                &mut master,
                tick * TICK_US,
                &mut rx_buf,
                &mut tx_buf,
            )
            .unwrap();
            loop {
                match slave.read(&mut slave_buf) {
                    Ok(0) => break,
                    Ok(n) => {
                        for &b in &slave_buf[..n] {
                            if let Some(Ok(McuFrame::Pong(p))) = decoder.push_byte(b) {
                                pong.get_or_insert(p);
                            }
                        }
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    Err(e) => panic!("slave read: {e}"),
                }
            }
        }
        let pong = pong.expect("no Pong reached the slave");
        assert_eq!(pong.ping_seq, 0x1234_5678);
        assert_eq!(pong.t1_companion_tx_us, 777_000);
    }

    /// Test-owned pipe whose reads and writes follow a script; an exhausted script reports
    /// `WouldBlock`, like an empty or full non-blocking pty.
    #[derive(Default)]
    struct ScriptedPipe {
        reads: std::collections::VecDeque<io::Result<Vec<u8>>>,
        writes: std::collections::VecDeque<io::Result<usize>>,
        written: Vec<u8>,
        empty_writes: usize,
    }

    impl Read for ScriptedPipe {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            match self.reads.pop_front() {
                Some(Ok(bytes)) => {
                    buf[..bytes.len()].copy_from_slice(&bytes);
                    Ok(bytes.len())
                }
                Some(Err(e)) => Err(e),
                None => Err(ErrorKind::WouldBlock.into()),
            }
        }
    }

    impl Write for ScriptedPipe {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            if buf.is_empty() {
                self.empty_writes += 1;
            }
            match self.writes.pop_front() {
                Some(Ok(n)) => {
                    let n = n.min(buf.len());
                    self.written.extend_from_slice(&buf[..n]);
                    Ok(n)
                }
                Some(Err(e)) => Err(e),
                None => Err(ErrorKind::WouldBlock.into()),
            }
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn encoded_ping() -> Vec<u8> {
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let ping = CompanionFrame::Ping(PingFrame {
            ping_seq: 0x0BAD_F00D,
            t1_companion_tx_us: 42_000,
        });
        encode_companion_frame(&ping, &mut wire).unwrap().to_vec()
    }

    // spec: sitl-physics / Pseudo-terminal simulated MCU for the unchanged companion trunk binary
    #[test]
    fn pty_tick_retries_interrupted_io_and_counts_partial_and_dropped_writes() {
        let ping = encoded_ping();
        let (head, tail) = ping.split_at(ping.len() / 2);
        let mut pipe = ScriptedPipe::default();
        pipe.reads.extend([
            Ok(head.to_vec()),
            Err(ErrorKind::Interrupted.into()),
            Ok(tail.to_vec()),
        ]);
        pipe.writes
            .extend([Ok(5), Err(ErrorKind::Interrupted.into()), Ok(3)]);
        let mut node = VirtualReflexNode::new(VehicleDomain::Rover);
        let (mut rx_buf, mut tx_buf) = ([0u8; 512], Vec::new());

        let io_counts = pty_tick(&mut node, &mut pipe, 1_000, &mut rx_buf, &mut tx_buf).unwrap();

        assert_eq!(io_counts.rx, ping.len());
        assert_eq!(io_counts.tx_written, 8);
        assert!(tx_buf.len() > 8, "a Pong alone is longer than 8 bytes");
        assert_eq!(io_counts.tx_dropped, tx_buf.len() - 8);
        assert_eq!(pipe.written, tx_buf[..8]);
        assert_eq!(pipe.empty_writes, 0);
        // Both halves were fed: the tick's output carries the Pong for the split Ping.
        let mut decoder = McuFrameDecoder::<512>::new();
        let pong = tx_buf
            .iter()
            .find_map(|&b| match decoder.push_byte(b) {
                Some(Ok(McuFrame::Pong(p))) => Some(p),
                _ => None,
            })
            .expect("Pong for the split Ping");
        assert_eq!(pong.ping_seq, 0x0BAD_F00D);
    }

    // spec: sitl-physics / Pseudo-terminal simulated MCU for the unchanged companion trunk binary
    #[test]
    fn pty_tick_writes_everything_and_stops_when_the_pipe_takes_it_all() {
        let mut pipe = ScriptedPipe::default();
        pipe.reads.push_back(Ok(encoded_ping()));
        pipe.writes.push_back(Ok(usize::MAX));
        let mut node = VirtualReflexNode::new(VehicleDomain::Rover);
        let (mut rx_buf, mut tx_buf) = ([0u8; 512], Vec::new());
        let io_counts = pty_tick(&mut node, &mut pipe, 1_000, &mut rx_buf, &mut tx_buf).unwrap();
        assert_eq!(io_counts.tx_written, tx_buf.len());
        assert_eq!(io_counts.tx_dropped, 0);
        assert_eq!(pipe.written, tx_buf);
        assert_eq!(pipe.empty_writes, 0);
    }

    // spec: sitl-physics / Pseudo-terminal simulated MCU for the unchanged companion trunk binary
    #[test]
    fn pty_tick_returns_hard_read_and_write_errors() {
        let mut node = VirtualReflexNode::new(VehicleDomain::Rover);
        let (mut rx_buf, mut tx_buf) = ([0u8; 512], Vec::new());

        let mut read_fails = ScriptedPipe::default();
        read_fails
            .reads
            .push_back(Err(ErrorKind::BrokenPipe.into()));
        let err =
            pty_tick(&mut node, &mut read_fails, 1_000, &mut rx_buf, &mut tx_buf).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::BrokenPipe);

        let mut write_fails = ScriptedPipe::default();
        write_fails.reads.push_back(Ok(encoded_ping()));
        write_fails
            .writes
            .push_back(Err(ErrorKind::BrokenPipe.into()));
        let err =
            pty_tick(&mut node, &mut write_fails, 2_000, &mut rx_buf, &mut tx_buf).unwrap_err();
        assert_eq!(err.kind(), ErrorKind::BrokenPipe);
    }
}
