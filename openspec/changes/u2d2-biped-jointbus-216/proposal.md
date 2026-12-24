# Proposal: Single-process CM5 U2D2 100 Hz Biped JointBus runner, XL430 voltage/temp telemetry & Gate-1 bench realignment

Track: `design` (safety-path changes in `crates/bbnav/src/trunk.rs` and biped arming, authority, failsafe, and actuator-output paths per `.agents/rules/safety-path.md`, plus four capability specs)
Addresses: #216
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the companion reads smart servo telemetry across the thirteen biped joints on the passive three-cell power hub:** each polling cycle reads velocity, position, input voltage, and temperature together in one bus transaction instead of two separate queries, and uses the lowest responding servo voltage as the active rail reading (or zero when no servo answers) so a sagging joint rail triggers a safe crouch before brownout.
- **When an operator starts the companion trunk with a USB servo adapter attached:** the companion checks and sets the Linux USB serial latency timer to one millisecond before starting the hundred-hertz servo loop or creating a flight recording, refusing to start if the timer cannot be confirmed at one millisecond rather than warning and running with sluggish bus timing, while default companion startup without the USB servo option stays unchanged and passive.
- **When a safety stop, link timeout, radio intervention, rail voltage sag, or clean shutdown happens while the biped is active on the USB servo bus:** the robot stays unpowered whenever the flight controller is disarmed, and once armed any teleop deadman expiry, remote disarm or crouch command, flight-controller radio override or disarm, board-to-board link timeout or reboot, low servo rail voltage, or clean process shutdown smoothly crouches the robot to its belly rest posture over seven-tenths of a second and cuts servo torque to zero watts, while an abrupt uncatchable process kill, Linux freeze, or unplugged USB cable leaves the servos holding their last commanded angle until the physical three-cell hub switch is cut.
- **When local USB servo telemetry feeds the fifty-hertz locomotion policy, flight recorder, and Gate-1 bench guides:** the policy supervisor validates local servo freshness directly on the companion clock inside the existing fifty-millisecond combined feedback budget without fabricating flight-controller timestamps, the flight recorder and read-only live view gain a self-describing joint telemetry channel alongside the existing board power health fields, and the architecture and bench documents replace the retired flight-controller servo buffer check with the companion USB latency soak, dual power telemetry check, and honest kill-switch fault procedure.

## Why

With the flight-controller servo driver retired in `#215` (freeing the flight controller's GPS connector) and the board-level power monitor already running on the companion computer (`PR #217`), Gate-1 PhoneBot now needs a single-process companion USB servo runner driving the thirteen smart servos at one hundred hertz, reading per-servo voltage and temperature from the passive three-cell power hub, fusing flight-controller inertial and safety-radio state with local servo feedback into the fifty-hertz locomotion policy and flight recorder, and realigning Gate-1 bench verification with the actual hardware topology. Because no physical bench rig runs in this session, all verification evidence is `modelled` or `compile-checked` (never hardware-`measured`).

## What Changes

- `crates/bbdxl`: extend the `#![no_std]`/`#![forbid(unsafe_code)]` codec with single-transaction `19 B` `Sync Read` (`Addr 128..=146`) decoding `Present Input Voltage` (`Addr 144`, `2 B` LE, `0.1 V/LSB -> mV`) and `Present Temperature` (`Addr 146`, `1 B`, `°C`) alongside velocity and position, plus minimum seen rail voltage aggregation.
- `crates/bbnav`: add workspace-local `bbdxl` dependency (zero new third-party crates), opt-in `--dxl-serial <path>` (`2 Mbps` `8N1`, `FlowControl::None`, exclusive lock) with fail-closed Linux FTDI `latency_timer = 1 ms` enforcement, `100 Hz` `Sync Write` + `Sync Read` paired with unmodified `bbcore::step_legged_reflex` (`LeggedPostureSupervisor`), companion-clock `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `bblink_ipc`, and self-describing `/joint/telemetry` `.mcap` + read-only Foxglove recording.
- `docs/` & `openspec/specs/`: realign `docs/ARCHITECTURE.md`, `docs/ROADMAP.md`, `docs/hardware/bench-wiring.md`, `docs/hardware/bench-verification-gate1.md`, and `openspec/specs/` (`dxl-bus`, `policy-runner`, `wire-link`, `telemetry-mcap`) for the CM5 `U2D2` topology, dual `ARK 12S PAB` + `XL430` power checks, and explicit `kill -9`/freeze/USB-disconnect `11.1 V` switch boundary.

## Capabilities

- Modified capabilities: `dxl-bus`, `policy-runner`, `wire-link`, `telemetry-mcap`.

## Impact

- Modified crates & files: `crates/bbdxl`, `crates/bbnav`, `docs/ARCHITECTURE.md`, `docs/ROADMAP.md`, `docs/hardware/bench-wiring.md`, `docs/hardware/bench-verification-gate1.md`, `openspec/specs/`.
- Planned gate files touched by `tasks.md`: `none`.
