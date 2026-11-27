## ADDED Requirements

### Requirement: Companion trunk opens Linux and macOS pseudo-terminals
`open_serial_trunk` SHALL open a Linux pseudo-terminal by path with the configured baud, `8N1`, RTS/CTS and the exclusive lock. On macOS only, when the first open fails with `ENOTTY` and the path is `/dev/ttys` followed by one or more digits, it SHALL reopen once with the line speed left unset and the same `8N1`, RTS/CTS and exclusive lock; every other path and error SHALL be returned unchanged.

#### Scenario: Pseudo-terminal open keeps the exclusive lock
- **WHEN** a test creates a pty pair, keeps both ends open, and calls `open_serial_trunk` on the slave path at `921_600` baud, then calls it a second time on the same path
- **THEN** the first call succeeds (on Linux directly, on macOS through the retry), the second returns `Err(TrunkError::SerialOpen(_))` because of the lock rather than `ENOTTY`, and bytes written to the opened stream are read from the master

#### Scenario: The macOS retry is limited to pseudo-terminal paths
- **WHEN** the retry predicate is evaluated for `/dev/ttys005`, `/dev/ttys`, `/dev/ttysa1`, `/dev/tty.usbserial-A1`, `/dev/cu.usbserial-A1` and `/dev/ttyAMA3`, each with an `ENOTTY` error, and for `/dev/ttys005` with a non-`ENOTTY` error
- **THEN** only `/dev/ttys005` with `ENOTTY` retries
