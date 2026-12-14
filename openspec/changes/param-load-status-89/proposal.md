# Proposal: Report boot parameter load status on the wire and inhibit arming on load failure

Track: `design` (alters arming and authority behaviour in safety-path files `crates/bbcore/src/mux.rs`, `crates/bbwire/src/lib.rs`, and `firmware/bbpilot/src/main.rs`, modifies capabilities `wire-link`, `crsf-mux`, and `param-store`, and adds spec requirements and wire surface)
Addresses: #89
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the flight controller boots and streams telemetry to the companion computer:** every telemetry message distinguishes a healthy loaded parameter store from each failure state (newer unsupported schema, corrupt unrecovered storage, or flash read failure), and the board-to-board link version advances so mismatched companion and flight-controller builds reject each other cleanly at startup instead of misreading telemetry.
- **When the flight controller cannot load a valid parameter store at boot:** telemetry reports the vehicle type as unknown instead of falsely claiming a quadcopter, flight recordings omit the vehicle type until a valid store is observed, and ground-station heartbeats stay in critical status rather than reporting a healthy vehicle while leaving the existing ground-station custom-mode bit layout unchanged.
- **When an operator tries to arm by radio switch or companion network command after a parameter load failure:** the vehicle refuses to arm, stays disarmed in failsafe authority with zero actuator output regardless of radio override or companion commands, and clears any pre-arm latch so a fresh disarm-to-arm cycle is required once valid parameters are loaded.
- **When a bench unit boots with a corrupt parameter store (such as after power loss during first-boot formatting):** the board stays safely disarmed with zero output rather than silently overwriting storage with factory defaults, and the bench guide documents how to recover it by erasing and reflashing over the debug probe while warning operators not to erase storage holding a newer firmware schema.

## Why

On `FlashReadFailed`, `CorruptUnrecovered`, or `UnsupportedNewerVersion`, `BootParamState::load_ecc` (`crates/bbcore/src/param.rs:2124-2145`) populates `active_params` with factory defaults (`vehicle_domain = 0`). `firmware/bbpilot/src/main.rs:169-170,240-253` then constructs `CommandMux::with_rc_policy(Quadcopter, Required)` and streams `domain = Quadcopter` at 250 Hz with no wire field for boot param status and no arming inhibit. A rover or boat with a bad Bank 2 store looks like a healthy quad on the wire and, once actuators are wired, would run quad arming and failsafe rules on an unknown airframe. Separately (#81 F7), no bench doc explains how to recover a `CorruptUnrecovered` store via SWD erase.

## What Changes

- Bump `WIRE_PROTOCOL_VERSION` to `4` in `crates/bbwire/src/lib.rs` (resolving #81 F9), add `ParamLoadStatus` (`Loaded`, `UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed`), add `param_status: ParamLoadStatus` to `McuTelemetry`, and change `McuTelemetry.domain` to `Option<VehicleDomain>` (`None` on load failure).
- Represent loaded vs unloaded parameter state directly in `bbcore::CommandMux` (`from_boot_params` / `apply_boot_params`), refusing both RC (`update_crsf`) and network (`request_network_arm` -> `NetworkArmReject::ParamsNotLoaded(status)`) arming and holding `McuFailsafe(FailsafeAction::Disarm)` whenever params are not loaded.
- Expose `boot_param_state()` on both `bbpilot` BSPs (`ark_h7`, `lucid_h7`), wire `main.rs` to build `CommandMux::from_boot_params` and stream `mux.domain()` and `mux.param_status()`, and update `bbnav` (`trunk`, `main`, `mcap_log`, `mavlink`, `sitl`) and `bbsim` callers.
- Document Bank 2 corrupt-store SWD recovery (`probe-rs erase --chip STM32H743IIKx` + reflash, and when not to erase) in `docs/hardware/bench-wiring.md` with a pointer from `docs/BOOTSTRAP.md`.

Out of scope: changing the cross-repo `0xB1` MAVLink custom-mode domain nibble (`bbops`), adding companion-trunk param writes (prohibited by `#31`), or wiring physical actuator outputs (`main.rs:231`).

## Impact

- `crates/bbwire/src/{lib.rs,trunk.rs}`, `crates/bbcore/src/{param.rs,mux.rs,imu.rs,lib.rs}`, `firmware/bbpilot/src/{main.rs,bsp/{ark_h7.rs,lucid_h7.rs}}`, `crates/bbnav/src/{trunk.rs,main.rs,mcap_log.rs,mavlink.rs,sitl.rs,soak/fault.rs}`, `crates/bbsim/src/reflex_node.rs`, `docs/hardware/bench-wiring.md`, `docs/BOOTSTRAP.md`, `openspec/specs/{wire-link,crsf-mux,param-store}/spec.md`. No gate files touched.
