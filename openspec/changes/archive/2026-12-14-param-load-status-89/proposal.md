# Proposal: Report boot parameter load status on the wire and inhibit arming on load failure

Track: `design` (alters arming and authority behaviour in safety-path files `crates/bbcore/src/mux.rs`, `crates/bbwire/src/lib.rs`, and `firmware/bbpilot/src/main.rs`, modifies capabilities `wire-link`, `crsf-mux`, and `param-store`, and adds spec requirements and wire surface)
Addresses: #89
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:75618bbf7124

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the flight controller boots and streams telemetry to the companion computer:** every telemetry message distinguishes a healthy loaded parameter store from each failure state (newer unsupported schema, corrupt unrecovered storage, or flash read failure), and the board-to-board link version advances so mismatched companion and flight-controller builds reject each other cleanly at startup instead of misreading telemetry.
- **When the flight controller cannot load a valid parameter store at boot:** telemetry reports the vehicle type as unknown instead of falsely claiming a quadcopter, flight recordings omit the vehicle type until a valid store is observed, and ground-station heartbeats stay in critical status with a fault-edge warning while leaving the existing ground-station custom-mode bit layout unchanged.
- **When an operator tries to arm by radio switch or companion network command after a parameter load failure:** the vehicle refuses to arm, stays disarmed in failsafe authority with zero actuator output regardless of radio override or companion commands, cannot be unlocked until a valid reboot loads parameters, and requires a fresh disarm-to-arm cycle on that reboot before arming.
- **When a bench unit boots with a corrupt parameter store (such as after power loss during first-boot formatting):** the board stays safely disarmed with zero output rather than silently overwriting storage, and the bench guide documents destructive full-chip erase and reflash recovery with an upfront warning about firmware and calibration loss, post-recovery checks, preservation of newer schemas, and separate diagnosis of flash read faults.

## Why

On `FlashReadFailed`, `CorruptUnrecovered`, or `UnsupportedNewerVersion`, `BootParamState::load_ecc` (`crates/bbcore/src/param.rs:2124-2145`) populates `active_params` with factory defaults (`vehicle_domain = 0`). `firmware/bbpilot/src/main.rs:169-170,240-253` then constructs `CommandMux::with_rc_policy(Quadcopter, Required)` and streams `domain = Quadcopter` at 250 Hz with no wire field for boot param status and no arming inhibit. A rover or boat with a bad Bank 2 store looks like a healthy quad on the wire and, once actuators are wired, would run quad arming and failsafe rules on an unknown airframe. Separately (#81 F7), no bench doc explains how to recover a `CorruptUnrecovered` store via SWD erase.

## What Changes

- Bump `WIRE_PROTOCOL_VERSION` to `4` in `crates/bbwire/src/lib.rs` (resolving #81 F9), add 4-variant unit `ParamLoadStatus` (`Loaded`, `UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed`), add `param_status: ParamLoadStatus` to `McuTelemetry`, and change `McuTelemetry.domain` to `Option<VehicleDomain>` (`Some(domain)` only on `Loaded`, `None` on all three faults).
- Represent boot parameter presence inside `bbcore::CommandMux` as `Option<(VehicleDomain, RcPolicy)>` constructed via `CommandMux::from_boot_params(&BootParamState)` (`domain() -> Option<VehicleDomain>`, unit `NetworkArmReject::ParamsNotLoaded`), refusing both RC and network arming and holding disarmed `McuFailsafe(FailsafeAction::Disarm)` whenever unloaded; recovery requires a valid reboot and fresh disarm evidence.
- Expose `boot_param_state()` on both `bbpilot` BSPs (`ark_h7`, `lucid_h7`), derive `param_status` once at boot in `main.rs` alongside `CommandMux::from_boot_params`, publish `mux.domain()` and `param_status` in `McuTelemetry`, and update `bbnav` (`trunk`, `main`, `mcap_log`, `mavlink`, `sitl`) and `bbsim` callers.
- Document destructive SWD erase and reflash recovery for `CorruptUnrecovered` once in `docs/hardware/bench-wiring.md` (linked from `docs/BOOTSTRAP.md`), distinguishing the Bank 2 parameter address range from full-chip erase scope, warning of firmware and calibration loss before the command, requiring post-recovery checks, preserving `UnsupportedNewerVersion`, and diagnosing `FlashReadFailed` separately.

Out of scope: changing the cross-repo `0xB1` MAVLink custom-mode domain nibble (`bbops`), adding in-place live recovery APIs (`apply_boot_params`) or companion-trunk param writes (`#31`), auto-formatting corrupt data, or lifting `board.enforce_disarmed()` (`main.rs:231`).

## Impact

- `crates/bbwire/src/{lib.rs,trunk.rs}`, `crates/bbcore/src/{param.rs,mux.rs,imu.rs,lib.rs}`, `firmware/bbpilot/src/{main.rs,bsp/{ark_h7.rs,lucid_h7.rs}}`, `crates/bbnav/src/{trunk.rs,main.rs,mcap_log.rs,mavlink.rs,sitl.rs,soak/fault.rs}`, `crates/bbsim/src/reflex_node.rs`, `docs/hardware/bench-wiring.md`, `docs/BOOTSTRAP.md`, `openspec/specs/{wire-link,crsf-mux,param-store}/spec.md`. No gate files touched.
