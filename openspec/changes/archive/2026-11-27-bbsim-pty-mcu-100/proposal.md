# Proposal: Simulated MCU on a Pseudo-Terminal for the Unchanged `bbnav trunk`

Track: `design` (edits `crates/bbnav/src/trunk.rs`, a safety-path file; adds a `wire-link` and a `sitl-physics` requirement; adds `bbsim` CLI surface)
Addresses: #100 (follow-up of #47 `OPEN-Q-3`; epic #21)
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:2f350cb5754e

## Decisions you are making by approving

- When a developer runs the simulator in its new board mode, it creates a pseudo-terminal, prints the path to pass to the companion program, and runs the simulated flight controller in real time against it. The simulator gains one direct dependency, a serial library the companion program already pulls in, so no new third-party package enters the build and the simulator needs no unsafe code (`OPEN-Q-1`).
- When the companion program opens a macOS pseudo-terminal, it currently refuses with "Not a typewriter", because macOS cannot set a line speed on one. With this change it retries once without setting the speed, but only for a macOS pseudo-terminal path; every real serial port, and every Linux port, opens exactly as today. On the real board nothing changes: the companion computer runs Linux, where the retry is not compiled (`OPEN-Q-2`).
- When the companion program connects to the simulated board, the vehicle stays disarmed and under the board's own failsafe authority, because no simulated RC transmitter arms it. Arming in this mode is not delivered here.

## Why

`bbsim::VirtualReflexNode` is the only simulated MCU, but it is reachable only in-process (#47). Nothing runs the unchanged `bbnav trunk --serial-port <path>` binary against it, so `open_serial_trunk` (`crates/bbnav/src/trunk.rs:1037-1043`) is not exercised in SITL.

Probing this session on macOS (Darwin 25.5.0, `design.md` Context) found the unchanged binary cannot open a pty at all: `bbnav trunk --serial-port /dev/ttys005` exits 1 with `serial open failed: Not a typewriter`. The lock, flow-control flag, byte I/O and output purge all work on that pty; only the line-speed ioctl fails.

## What Changes

- `bbsim mcu --pty [--domain rover|quad|boat]`: opens a non-blocking pty pair with `mio_serial::SerialStream::pair`, holds the slave open, prints its path, and drives `VirtualReflexNode::with_physics` at wall-clock 1 kHz over the master side.
- `open_serial_trunk`: on macOS only, when the open fails with `ENOTTY` and the path is a pty slave (`/dev/ttys` + digits), reopen once with the line speed left unset. Same `8N1`, RTS/CTS flag and exclusive lock.
- Tests: the macOS retry, a Linux test that `open_serial_trunk` opens a pty by path (CI runs Linux), and the runner's non-blocking behaviour with no reader. A manual smoke reaching `clock_locked=true` is recorded in the PR.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `sitl-physics`: adds the pty-attached simulated MCU.
- `wire-link`: the companion trunk opens Linux and macOS pseudo-terminals.

## Impact

- Code: `crates/bbsim/{Cargo.toml,src/main.rs}`, one new `crates/bbsim/src/pty_mcu.rs`, `crates/bbnav/src/trunk.rs` (`open_serial_trunk` and its tests). `Cargo.lock` gains a `bbsim -> mio-serial` edge, no new package.
- No wire-format, parameter or firmware change. #24 (in-process `tokio::io::duplex` runner) is unaffected and can land in either order.
