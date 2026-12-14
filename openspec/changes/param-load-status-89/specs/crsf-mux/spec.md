## ADDED Requirements

### Requirement: Parameter-load arming inhibit and fail-closed failsafe lock in CommandMux
`bbcore::CommandMux` SHALL represent unloaded boot parameter states explicitly (`domain() == None`, `param_status() != Loaded`) without substituting `Quadcopter`, refusing RC and network arming and holding disarmed `McuFailsafe(FailsafeAction::Disarm)` until valid parameters are loaded via `apply_boot_params` and a fresh clean disarm-to-arm cycle occurs.

#### Scenario: RC and network arm requests are refused in every param failure state and no pre-arm latch survives recovery
- **WHEN** `CommandMux` is constructed from `BootParamState` for each failure status (`UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed`) and receives a clean RC disarm-to-arm switch cycle at idle throttle with override ON, a companion `Disarmed` + neutral setpoint + `request_network_arm`, and subsequent `step` calls, followed by `apply_boot_params` with a `Loaded` `Rover` store and an immediate arm-high frame without cycling the switch low
- **THEN** in every failure state `domain()` is `None`, `param_status()` matches the exact failure variant, RC arming keeps `armed == false` and `seen_clean_disarm == false`, `request_network_arm` returns `Err(NetworkArmReject::ParamsNotLoaded(status))` before `RcPolicy` or sequence mutation, `update_companion_command` sets neither `seen_companion_disarm` nor launch demand, `step` outputs disarmed `McuFailsafe(FailsafeAction::Disarm)`, and after recovery arming remains refused until a fresh clean disarm-to-arm cycle occurs
