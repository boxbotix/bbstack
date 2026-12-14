## ADDED Requirements

### Requirement: Parameter-load arming inhibit and fail-closed failsafe lock in CommandMux
`bbcore::CommandMux` SHALL represent missing boot parameter configuration as `Option<(VehicleDomain, RcPolicy)>` (`None` on any non-`Loaded` `BootParamState`), exposing `domain() -> Option<VehicleDomain>`, refusing RC and network arming (`NetworkArmReject::ParamsNotLoaded`), locking out `reset` and setters, and returning disarmed `McuFailsafe(FailsafeAction::Disarm)` until a valid reboot constructs a fresh mux.

#### Scenario: RC and network arm requests are refused in every param failure state and a valid reboot requires a fresh clean cycle
- **WHEN** `CommandMux::from_boot_params` runs for each failure status (`UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed`) and receives `set_domain`/`set_rc_policy`/`reset`, an RC disarm-to-arm switch cycle at idle throttle with override ON, a companion `Disarmed` + neutral setpoint + `request_network_arm`, and `step` calls
- **AND** a fresh reboot constructs `CommandMux::from_boot_params` from a `Loaded` `Rover` store receiving arm-held-high then a clean cycle
- **THEN** in every failure state `domain()` is `None`, `reset` and setters cannot unlock the mux, RC keeps `armed == false` and `seen_clean_disarm == false`, `request_network_arm` returns `Err(NetworkArmReject::ParamsNotLoaded)` before policy or sequence changes, `update_companion_command` latches neither disarm nor launch demand, and `step` returns unarmed, unlaunched `McuFailsafe(FailsafeAction::Disarm)`
- **AND** the fresh valid reboot refuses arm-held-high until a clean disarm-to-arm cycle occurs
