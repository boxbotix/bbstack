# Design: Simulated MCU on a Pseudo-Terminal (#100)

## Context

Opened this session at `origin/main` `c1ba7d9`:

- `crates/bbsim/src/main.rs:5-22`: `bbsim` has no `mcu` subcommand; unknown commands exit 2.
- `crates/bbsim/Cargo.toml:9-12`: `bbsim` depends only on `bbcore`, `bbcrsf`, `bbwire`; no async runtime.
- `crates/bbsim/src/reflex_node.rs:91` `with_physics`, `:157` `feed_companion_bytes(rx_us, &[u8])`, `:173` `step_1khz(now_us)`, `:237` `poll_companion_tx(tx_us, &mut Vec<u8>)`: a byte-in/byte-out node that needs only a clock and a byte pipe.
- `crates/bbnav/src/trunk.rs:1021-1028` `build_serial_port_builder`: `8N1`, `FlowControl::Hardware`, `cfg.baud_rate`; `:141-150` `validate` rejects any baud outside `921_600..=3_000_000` (`crates/bbwire/src/trunk.rs:26`).
- `trunk.rs:1037-1043` `open_serial_trunk`: `SerialStream::open`, then `set_exclusive(true)` (`TIOCEXCL` + `flock`) on Unix.
- `trunk.rs:1957`: `ClearBuffer::Output` is the `Stale` / write-timeout TX purge.
- `trunk.rs:6856-6893`: an existing test pairs a pty and asserts a second `open_serial_trunk` on its path fails. On macOS that assertion passes for the wrong reason (below).
- `Cargo.lock`: `libc 0.2.191`, `nix 0.26.4` (via `serialport`) and `0.31.4` (via `mio-serial`), `serialport 4.10.1`, `mio-serial 5.0.7`, `tokio-serial 5.5.0` are all present through `bbnav`'s `tokio-serial`. Workspace `Cargo.toml:32` pins `tokio-serial` with `default-features = false`.
- `serialport-4.10.1/src/posix/termios.rs:88-100`: on macOS every open with baud `> 0` calls the `IOSSIOSPEED` ioctl; its own comment says this "will fail with the `ENOTTY` error" on a pseudo-terminal. `mio-serial-5.0.7/src/lib.rs:119-126,524-541`: `SerialStream::pair` wraps `TTYPort::pair` and sets `O_NONBLOCK` on both ends.
- CI runs only `ubuntu-latest` (`.github/workflows/ci.yml:20`).

### Empirical findings (macOS Darwin 25.5.0 arm64, scratch probes outside the repo, read-only on it)

| Step on `/dev/ttys005` | Result |
| --- | --- |
| unchanged `target/debug/bbnav trunk --serial-port <pty> --duration-ms 1500` | exit 1, `serial open failed: Not a typewriter`, with or without the probe holding the slave |
| `TIOCEXCL`, `flock(LOCK_EX)`, raw `tcsetattr`, `tcflush(TCIOFLUSH)` | ok |
| `CRTSCTS` set and read back | ok, flag sticks; `read_clear_to_send` returns `ENOTTY` (no modem lines, flag is inert) |
| `cfsetspeed(B115200 / B230400)` via `tcsetattr` | ok |
| `IOSSIOSPEED` at `921600` and `115200` | `ENOTTY` (the sole failure) |
| `serialport::new(pty, 0)` + `FlowControl::Hardware` + `set_exclusive(true)` | ok; a second open fails `Unable to acquire exclusive lock` |
| bytes companion→master and master→companion | ok both ways |
| `clear(ClearBuffer::Output)` | ok |
| drop and reopen while the simulator holds master and slave | ok |
| `tcdrain` on the slave before the master reads | blocks; `bbnav` never flushes in production code (only tests at `trunk.rs:7412`, `:8399`) |

So on macOS the existing pty test at `trunk.rs:6889-6893` gets its `Err` from `ENOTTY`, not from the lock. Linux was not probed: no Linux host or local container image was available. `serialport` sets speed on Linux with `TCSETS2`/`BOTHER`, which is expected to work on a pty; task 3.2 makes CI prove it.

## Goals / Non-Goals

- Goals: `bbsim mcu --pty` drives `VirtualReflexNode` at wall-clock 1 kHz over a pty; the unchanged `bbnav trunk --serial-port <pty>` reaches `clock_locked=true` against it on macOS and Linux.
- Non-goals: arming or RC in pty mode; modelling RTS/CTS stalls (a pty has no modem lines); Windows; a CI test that runs both binaries on wall-clock time (flake risk under the merge gate).

## Decisions

### D1. Pty dependency (`OPEN-Q-1`, owner ruling)

- **A (recommended): `mio-serial` direct, `default-features = false`.** Already in `Cargo.lock`; `SerialStream::pair` returns both ends `O_NONBLOCK` with std `Read`/`Write` (`WouldBlock` when empty or full), so the 1 kHz loop never blocks and `bbsim` stays free of `unsafe`. Cost: one manifest line. Forecloses nothing; the pty pair is the same `TTYPort::pair` `bbnav`'s existing test uses.
- **B: `serialport` direct.** Also in the lock, but `TTYPort::pair` leaves the master blocking; reads need poll timeouts and a full slave input queue can block a write and stall the tick.
- **C: `nix` (`term`).** In the lock; `posix_openpt`/`grantpt`/`unlockpt`/`ptsname`, raw mode and `O_NONBLOCK` by hand, about 40 more lines; `ptsname` is `unsafe` on macOS.
- **D: `libc`.** Raw FFI; needs `unsafe` in `bbsim`; most code.

### D2. macOS line-speed failure (`OPEN-Q-2`, owner ruling; safety-path file)

- **A (recommended): narrow retry in `open_serial_trunk`.** `#[cfg(target_os = "macos")]`: if the first open fails with `ENOTTY` and the path is `/dev/ttys` followed only by digits (macOS's pty-slave namespace; real adapters are `/dev/tty.*`/`/dev/cu.*`), reopen once with baud `0`, which skips `IOSSIOSPEED` and keeps `8N1`, RTS/CTS and the exclusive lock. About 15 lines plus a macOS test. Blast radius: macOS pty opens only. Forecloses nothing.
- **B: Linux only.** No `trunk.rs` change; on macOS `bbsim mcu --pty` runs but `bbnav` cannot attach, so laptop SITL (M1.5's host) gets no pty smoke. Forecloses the macOS half of #100's DoD.
- **C: explicit `bbnav trunk --pty` flag** that skips the speed set. Adds companion CLI surface; misused on a real macOS port it opens at the termios default speed and never locks.

Physical outcome per case (`.agents/rules/safety-path.md`):

- Companion on the CM5/Jetson (Linux), any port: the retry is not compiled; open behaviour and the vehicle's response are unchanged. Compile-checked.
- macOS companion, real USB-serial adapter: path never matches; unchanged. Modelled (path test).
- macOS companion, pty, no `bbsim`: opens, never locks; the MCU side does not exist, so no vehicle moves. Modelled.
- macOS companion, pty, `bbsim mcu --pty`: clock locks; the simulated vehicle stays disarmed under `McuFailsafe` (no RC). Modelled (smoke run).

### D3. Runner shape (agent choice, no ruling needed)

A single-thread `std` loop in `crates/bbsim/src/pty_mcu.rs`: MCU time is `Instant::elapsed` µs; each 1 ms deadline reads all available master bytes into `feed_companion_bytes`, calls `step_1khz`, then `poll_companion_tx` and writes to the master. `WouldBlock` on write drops the rest of that tick's bytes, as a UART with nobody listening would. The slave stays open for the process lifetime so the pty survives `bbnav` restarts. Tick lateness is reported through the node's existing `max_loop_dt_us`. Alternative: a tokio runtime in `bbsim`; rejected as a new runtime dependency for one loop.

### Adopter seam

`bbsim mcu --pty` prints `pty: <path>` on one stdout line, then runs until `SIGINT`. Developers on #24 need nothing from this: the in-process `tokio::io::duplex` path (`trunk.rs:1228`) is untouched. If they do nothing, `bbnav trunk` on Linux behaves as today.

## Risks / Trade-offs

- Bytes the simulator writes while no companion is attached queue in the slave's input buffer; the next `bbnav` reads stale Pongs and telemetry once. COBS resync and Ping/Pong sequence matching already discard them (`unmatched_pongs`). The macOS retry also skips `serialport`'s open-time `tcflush` (`tty.rs:171-173`, baud `> 0` only).
- Wall-clock 1 kHz on a laptop jitters by up to a few ms; the node uses measured `dt`, and the 200 ms failsafe bound is far above it.
- The path-prefix check is a heuristic; a macOS device named `/dev/ttys<digits>` that is not a pty would also retry. None exist on stock macOS.

## Migration Plan

One PR. No wire, parameter or firmware migration; `bbsim` gains a subcommand.

## Open Questions

- `OPEN-Q-1` (owner ruling): D1 dependency. Recommended A.
- `OPEN-Q-2` (owner ruling): D2 macOS handling. Recommended A.
