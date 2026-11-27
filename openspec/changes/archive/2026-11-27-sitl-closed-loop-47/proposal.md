# Proposal: One Protocol Implementation and a Closed SITL Loop

Track: `design` (touches `firmware/bbpilot/src/main.rs` and `rc.rs`, safety-path files; adds exported `bbsim` surface that #24 adopts; touches `crsf-mux`, `sitl-physics` and `fault-soak`)
Addresses: #47 (epic #43); coordinates with #24 (M1.5b SITL runner)
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:783fa1d5df9b

## Decisions you are making by approving

- When the flight controller's per-tick input handling runs, on hardware or in simulation, it runs one shared piece of code: RC updates in arrival order, then the newest companion command, then the authority decision. On the real board nothing changes in any case; the motors and the arming output stay held at their disarmed state exactly as today.
- When two companion commands reach the simulated flight controller within one millisecond, the simulated vehicle acts only on the newer one, as the real board already does. Soak results that relied on every command being applied may shift; the 200 ms failsafe and 300 ms stick deadman limits do not.
- When the simulated board answers a clock ping, it stamps the reply when it actually sends it, as the real board does, instead of adding a fixed made-up delay. Clock-sync numbers in soak reports change slightly.
- When anyone runs either soak, the companion side is the real companion trunk code and the board side is the real board endpoints. To allow that, the companion program depends on the simulator, both soaks live in the companion program, and the fault soak command moves from the simulator program to the companion program (`OPEN-Q-2`).
- When RC input is converted for the authority decision, one conversion is used everywhere; the RC parser library gains a dependency on the core control library to host it (`OPEN-Q-1`).
- Running the unchanged companion program against a simulated serial port is not delivered here; it moves to a follow-up issue (`OPEN-Q-3`, ruled deferred).

## Why

The companion-MCU protocol has three implementations per side (#47). `bbsim` and `bbnav soak` each fake the MCU: they apply every command frame in order (`crates/bbsim/src/fault_soak.rs:186`, `crates/bbnav/src/soak.rs:201`) and stamp Pongs at `rx + 25 us` / `rx + 30 us` (`fault_soak.rs:191`, `soak.rs:204`), while firmware applies only the newest command per tick (`firmware/bbpilot/src/main.rs:118-120`) and stamps Pongs at TX time (`firmware/bbpilot/src/bsp/ark_h7.rs:1467-1472`). Each soak also fakes the companion instead of using `CompanionTrunkCore` (`crates/bbnav/src/trunk.rs:266`). A green soak says nothing about the firmware, and #24 would add a fourth copy.

## What Changes

- The firmware's per-tick input step (`main.rs:102-123`) and RC snapshot mapping (`firmware/bbpilot/src/rc.rs:62-83`) move into host-testable `no_std` code; firmware calls it from both existing call sites (`main.rs:198`, `:206`, `:223`).
- `bbsim::VirtualReflexNode` is rebuilt on `McuRcEndpoint` + `RcPendingBridge`, `McuTrunkEndpoint::encode_next_outbound`, a latest-command slot and the shared step. It is the only simulated MCU.
- `bbnav` depends on `bbsim`; `run_soak` and `run_fault_campaign` drive `CompanionTrunkCore` against `VirtualReflexNode`. `SimulatedMcuEndpoint`, the inline companions and the duplicate `SplitMix64` are deleted.
- A deterministic test runs `CompanionTrunkCore` → `McuTrunkEndpoint` → `CommandMux` → `mix_safe_envelope` → `SitlVehicle` and back.

## Capabilities

### New Capabilities
- None.

### Modified Capabilities
- `crsf-mux`: adds the shared per-tick input ordering requirement.
- `sitl-physics`: adds the firmware-faithful simulated MCU and closed-loop requirement.
- `fault-soak`: both soaks run on the real endpoints and live in `bbnav`.

## Impact

- Code: `firmware/bbpilot/src/{main,rc}.rs`, `crates/bbcore` (new `reflex` module), `crates/bbcrsf`, `crates/bbsim`, `crates/bbnav/src/{soak,lib,main}.rs`, `crates/bbnav/Cargo.toml`, `docs/architecture/control-mux-and-protocols.md`. No wire-format change; `crates/bbnav/src/trunk.rs` (draft PR #93) is not edited.
- #24 adopts `VirtualReflexNode` from `bbnav` (design.md, Adopter seam).
