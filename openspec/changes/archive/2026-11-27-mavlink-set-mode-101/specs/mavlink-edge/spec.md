## ADDED Requirements

### Requirement: DO_SET_MODE accepts only the bbstack 0xB1 custom-mode word
`MAV_CMD_DO_SET_MODE (176)` SHALL stage a `CompanionMode` only when `param1` has `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED` and `param2` is an `f32`-exact `0xB1` word for the adapter's own domain with a non-`Disarmed` mode. Any other `param2`, including every integer below `2^31` and so every PX4-convention `main_mode`, SHALL get `MAV_RESULT_DENIED` and leave the staged mode unchanged. `param3` SHALL NOT select a mode.

#### Scenario: PX4-convention main_mode and sub_mode pairs are denied without staging
- **WHEN** a `LoopbackTrusted` adapter with a staged `HoldPosition` receives `DO_SET_MODE(1, param2, param3)` for every integer `param2` and `param3` in `0..=255`, and for `param2 = 2^31 - 128`
- **THEN** every command is answered `MAV_RESULT_DENIED`, no companion command is produced, and the staged mode stays `HoldPosition`

#### Scenario: 0xB1 words select modes only for the adapter's own domain
- **WHEN** a `SurfaceBoat` adapter receives `DO_SET_MODE(1, word as f32, 0)` for words `0xB100_2100`, `0xB100_2200`, `0xB100_2300`, `0xB100_0300` and `0xB100_2000`
- **THEN** the first three stage zeroed `TeleopVelocity`, zeroed `AutonomousVelocity` and `HoldPosition` with `MAV_RESULT_ACCEPTED`, and the wrong-domain and `Disarmed` words are answered `MAV_RESULT_DENIED` with nothing staged
