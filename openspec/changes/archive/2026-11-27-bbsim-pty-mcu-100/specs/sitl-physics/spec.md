## ADDED Requirements

### Requirement: Pseudo-terminal simulated MCU for the unchanged companion trunk binary
`bbsim mcu --pty` SHALL open a non-blocking pseudo-terminal pair, print the slave path on one stdout line as `pty: <path>`, keep the slave open for the process lifetime, and drive `VirtualReflexNode::with_physics` at wall-clock 1 kHz over the master side: each tick feeds every available master byte to the node, steps it, and writes the node's outbound frames, dropping the remainder of a tick's bytes when the master would block. No synthetic RC is sent, so the simulated vehicle stays disarmed.

#### Scenario: The runner answers a Ping over a pty and never blocks without a reader
- **WHEN** the runner is driven over a pty pair for 2,000 simulated ticks with nothing reading the slave, and separately for 50 ticks over a fresh pair after a test writes one encoded companion `Ping` (`ping_seq` `0x1234_5678`, `t1` `777_000 us`) to the slave and reads it
- **THEN** no unread tick waits on the full pty (each returns within `100 ms`), some outbound bytes are written and some are dropped, and the slave reader decodes a `Pong` echoing `ping_seq` `0x1234_5678` and `t1` `777_000 us`

#### Scenario: `bbsim mcu` requires `--pty` and a known domain
- **WHEN** `bbsim mcu` is parsed with `--pty`, `--pty --domain quad`, `--pty --domain boat`, no arguments, `--pty --domain plane`, `--pty --domain` and `--pty --serial`
- **THEN** the first three select `Rover`, `Quadcopter` and `SurfaceBoat`, and the rest are rejected

#### Scenario: Manual smoke against the unchanged companion binary
- **WHEN** `bbsim mcu --pty` runs and `bbnav trunk --serial-port <printed path> --duration-ms 3000` is started against it on macOS or Linux
- **THEN** the final `bbnav trunk` status line reports `clock_locked=true` and `transport_closed=false`
