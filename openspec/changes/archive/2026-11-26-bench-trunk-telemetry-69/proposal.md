# Proposal: Bench Telemetry Sensor Freshness & Companion Trunk Gate-3 Hardening

Track: `design` (alters wire telemetry schema, firmware telemetry composition, and companion serial trunk behavior on the safety path)
Addresses: #69, #9 (Gate 3 producer), #55 (companion serial trunk)
Author: `gemini` (`gemini-4-carbon`, `medium`)
Approved-by: coby (2026-11-26) sha256:237b420abd86

## Decisions you are making by approving

- When the flight controller has not yet read its motion sensor at startup, or when the motion sensor disconnects or fails a read after startup, telemetry sent to the companion computer explicitly marks whether a valid reading exists, whether the latest read succeeded, how old the last good reading is, and how many sensor faults occurred, instead of sending fake level-gravity numbers or repeating old motion readings as if they were live; motors and servos remain disarmed throughout bench testing.
- When an operator runs the companion trunk tool on the bench with the explicit bench-hold flag enabled, the companion computer periodically sends a stationary hold command once clock synchronization locks so unplugging the trunk cable or killing the companion process exercises a real transition from companion control into flight-controller failsafe while keeping default trunk startup silent.
- When a second companion process tries to open a serial port that is already in use, startup fails immediately instead of mixing two byte streams on the same wire, and when the serial link goes stale during a cable pull or flow-control stall, queued outbound bytes in the operating-system serial buffer are discarded so reconnecting starts cleanly instead of bursting old frames.

## Why

On `main`, `firmware/bbpilot/src/main.rs:231-251` substitutes `board.last_imu_sample()` indefinitely after an `SPI1` disconnect or `[0.0; 3]` / `[0.0, 0.0, -9.806_65]` before the first sample while `McuTelemetry.uptime_us` (`crates/bbwire/src/lib.rs:151-164`) advances without validity, sample age, or IMU fault counts (`#69`), allowing `crates/bbnav/src/mavlink.rs:1788-1795` to treat stale cached rates as live. Meanwhile, `crates/bbnav/src/trunk.rs:818` ignores `set_exclusive(true)` errors and never purges OS tty TX buffers on `LinkHealthState::Stale` (`#55`), and uncommanded `bbnav trunk` (`tx_cmds=0` after `#35`) leaves `docs/hardware/bench-wiring.md:138` Gate 3 stuck in `McuFailsafe` instead of testing `CompanionAutonomous -> McuFailsafe` (`#9`).

## What Changes

- Extend `bbwire::McuTelemetry` with explicit IMU observation state (`ImuTelemetry`: unavailable vs timestamped sample + latest-poll status) and cumulative `imu_fault_count` (`OPEN-Q-1`), wiring `bbpilot`, `bbnav::mavlink`, `bbnav::soak`, and `bbsim` consumers.
- Add an opt-in periodic `HoldPosition` bench producer (`--bench-hold`, default off) to `bbnav trunk` and update `docs/hardware/bench-wiring.md` Gate 3 (`OPEN-Q-2`).
- Enforce `SerialStream::set_exclusive(true)` failure as a hard `TrunkError` in `open_serial_trunk` and flush OS tty output buffers on `Stale` / write stalls (`OPEN-Q-3`).

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `wire-link`: Add explicit IMU sample availability, sample timestamp/freshness, and fault-counter telemetry in `McuTelemetry`, plus exclusive serial-port locking, `Stale` TX buffer purge, and opt-in `--bench-hold` Gate 3 command production in `bbnav::trunk`.

## Impact

- `crates/bbwire/src/lib.rs`, `firmware/bbpilot/src/{main.rs,bsp/ark_h7.rs,bsp/lucid_h7.rs}`, `crates/bbnav/src/{main.rs,trunk.rs,mavlink.rs,soak.rs}`, `crates/bbsim/src/fault_soak.rs`, `docs/hardware/bench-wiring.md`, and `openspec/specs/wire-link/spec.md`.
