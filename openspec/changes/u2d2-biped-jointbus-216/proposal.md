# Proposal: Single-process CM5 U2D2 100 Hz Biped JointBus runner, XL430 voltage/temp telemetry & Gate-1 bench realignment

Track: `design` (safety-path changes in `crates/bbnav/src/trunk.rs` and biped arming, authority, failsafe, and actuator-output paths per `.agents/rules/safety-path.md`, plus four capability specs)
Addresses: #216
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:235aa3aeca08

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the companion reads smart servo telemetry across the thirteen biped joints on the passive three-cell power hub:** each polling cycle reads velocity, position, input voltage, and temperature together in one bus transaction instead of two separate queries, uses the lowest valid responding servo voltage in that cycle as the active rail reading (or zero when none respond) without substituting stale readings, and keeps missing servos faulted so a sagging joint rail triggers a safe crouch before brownout.
- **When an operator starts the companion trunk with a USB servo adapter attached:** the companion checks the Linux USB serial latency timer before starting the hundred-hertz servo loop or creating a flight recording, accepts an already-configured one-millisecond timer without requiring write access, attempts to set and read back one millisecond if higher, and refuses startup if the timer is missing, unreadable, invalid, or cannot be confirmed at one millisecond, while standalone soak stays torque-off and default startup without the USB servo option stays unchanged and passive.
- **When a safety stop, link timeout, radio intervention, rail voltage sag, or clean shutdown occurs during USB servo control:** disarmed startup, passive soak, and inactive joints stay torque-off; from active USB servo control, a flight-controller armed-to-disarmed report blocks further motion targets immediately and permits only the seven-tenths-of-a-second cosine crouch to belly rest followed by disabling servo torque and local disarming requiring a fresh arm cycle (while real local radio-disarm or an already disarmed local state still cuts torque on the same tick); that same active crouch-then-torque-disable outcome applies to walking teleop silence, radio link loss or disconnect, remote disarm or crouch commands, flight-controller radio override, board-to-board link timeout or reboot, low servo rail voltage without recovery on rebound, and bounded clean process shutdown; and because disabling torque does not prove measured zero electrical draw and a working bus is required, an uncatchable process kill, Linux freeze, or unplugged USB cable is treated as holding the last commanded angle until the physical three-cell hub switch is cut.
- **When local USB servo telemetry feeds the fifty-hertz locomotion policy, flight recorder, and Gate-1 bench guides:** the policy supervisor validates local servo freshness directly on the companion clock at both entry and staging inside the fifty-millisecond bounded feedback window without fabricating flight-controller timestamps, the flight recorder and read-only live view add a self-describing joint telemetry channel while keeping the carrier board power health channel separate and all existing channels unchanged, and the architecture and bench guides replace the retired flight-controller servo buffer check with the companion USB latency soak, dual power telemetry check, and updated fault and power-switch procedure.

## Why

With the flight-controller servo driver retired in `#215` (freeing the flight controller's GPS connector) and the companion carrier's `ARK 12S PAB` digital power monitor already running on `/trunk/health` (`PR #217`), Gate-1 PhoneBot now needs a single-process companion USB servo runner driving the thirteen smart servos at `100 Hz`, reading per-servo voltage and temperature from the passive `11.1 V` hub, fusing flight-controller inertial and safety-radio state with local servo feedback into the `50 Hz` locomotion policy and `.mcap` flight recorder, and realigning Gate-1 bench verification with the actual hardware topology. All design questions (`OPEN-Q-1..OPEN-Q-4`) are resolved per design judge ruling `issuecomment-8040121410`. Because no physical bench rig runs in this session, all verification evidence is `modelled` or `compile-checked` (never hardware-`measured`).

## What Changes

- `crates/bbdxl`: extend the `#![no_std]`/`#![forbid(unsafe_code)]` codec with single-transaction `19 B` `Sync Read` (`Addr 128..=146`) decoding `Present Input Voltage` (`Addr 144`, `2 B` LE, `0.1 V/LSB -> mV`) and `Present Temperature` (`Addr 146`, `1 B`, `°C`) alongside velocity and position, plus per-cycle minimum valid rail voltage aggregation (no stale voltage substitution, missing IDs kept faulted).
- `crates/bbnav`: add workspace-local `bbdxl` dependency (zero new third-party crates), opt-in `--dxl-serial <path>` (`2 Mbps` `8N1`, `FlowControl::None`, exclusive lock) with fail-closed Linux FTDI `latency_timer = 1 ms` check (accepting read-only `1 ms`, setting + reading back if `> 1`), `100 Hz` `Sync Write` + `Sync Read` paired with unmodified `bbcore::step_legged_reflex`, companion-clock `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` (`50_000 us` bounded age passes / `50_001 us` fails) and `bblink_ipc`, and self-describing `/joint/telemetry` `.mcap` + read-only Foxglove recording.
- `docs/` & `openspec/specs/`: realign `docs/ARCHITECTURE.md`, `docs/ROADMAP.md`, `docs/hardware/bench-wiring.md`, `docs/hardware/bench-verification-gate1.md`, and `openspec/specs/` (`dxl-bus`, `policy-runner`, `wire-link`, `telemetry-mcap`) for the CM5 `U2D2` topology, dual `ARK 12S PAB` (`INA238`) + `XL430` power checks, and explicit `kill -9`/freeze/USB-disconnect `11.1 V` switch boundary.

## Capabilities

- Modified capabilities: `dxl-bus`, `policy-runner`, `wire-link`, `telemetry-mcap`.

## Impact

- Modified crates & files: `crates/bbdxl`, `crates/bbnav`, `docs/ARCHITECTURE.md`, `docs/ROADMAP.md`, `docs/hardware/bench-wiring.md`, `docs/hardware/bench-verification-gate1.md`, `openspec/specs/`.
- Planned gate files touched by `tasks.md`: `none`.
