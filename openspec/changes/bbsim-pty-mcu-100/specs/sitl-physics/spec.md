## ADDED Requirements

### Requirement: Pseudo-terminal simulated MCU for the unchanged companion trunk binary
`bbsim mcu --pty` SHALL open a non-blocking pseudo-terminal pair, print the slave path on one stdout line as `pty: <path>`, keep the slave open for the process lifetime, and drive `VirtualReflexNode::with_physics` at wall-clock 1 kHz over the master side: each tick feeds every available master byte to the node, steps it, and writes the node's outbound frames, dropping the remainder of a tick's bytes when the master would block. No synthetic RC is sent, so the simulated vehicle stays disarmed.

#### Scenario: The runner answers a Ping over a pty and never blocks without a reader
- **WHEN** the runner is driven over a pty pair for 50 ticks, first with nothing reading the slave, then with a test writing one encoded companion `Ping` to the slave and reading it
- **THEN** every tick returns within the tick budget while nothing reads, and the slave reader decodes a `Pong` echoing that `Ping`'s sequence number

#### Scenario: Manual smoke against the unchanged companion binary
- **WHEN** `bbsim mcu --pty` runs and `bbnav trunk --serial-port <printed path> --duration-ms 3000` is started against it on macOS or Linux
- **THEN** the final `bbnav trunk` status line reports `clock_locked=true` and `transport_closed=false`
