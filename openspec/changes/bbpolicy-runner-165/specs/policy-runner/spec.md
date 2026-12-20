## ADDED Requirements

### Requirement: Deterministic `bbpolicy` observation assembly and `tract-onnx` inference
`crates/bbpolicy` (`std`, `#![forbid(unsafe_code)]`, `tract-onnx`) SHALL validate `PolicyConfig` and single-input/output `.onnx` shapes (`[1, 9 + 3*N]` -> `[1, N]`, `1 <= N <= 16`) at load, assemble `[g_body, body_rates, twist, q_delta, dq, prev_action]` in ascending `active_mask` bit order (`ObsFrame::{Frd, Flu}`), reject invalid inputs/outputs, clip actions, clamp `q_target`, and pack `LeggedJointTargets::from_physical`.

#### Scenario: Golden-tensor ONNX forward pass matches independent reference oracle across FRD and FLU
- **WHEN** `PolicyRunner` loads a checked-in multi-layer `.onnx` fixture (`Gemm -> Tanh -> Gemm`) with validated `PolicyConfig` (`q_min <= q_default <= q_max` in `±2π`, `kp_scale`/`kd_scale` in `[0.0, 2.0]`, `action_scale >= 0`, `action_clip > 0`) and executes multi-step ticks over non-trivial tilted quaternions, angular rates, twist, active joint angles/velocities, and updated clamped `prev_action` in both `ObsFrame::Frd` and `ObsFrame::Flu`
- **THEN** every observation element, raw/clamped action, and packed `LeggedJointTargets` angle matches an independent pure-Rust reference forward pass within `1e-5` (and wire quantization LSB), `vel`/`trq` remain zero, and inactive bits remain zeroed

#### Scenario: Non-finite tensors, degenerate quaternions, missing mask coverage, and active joint faults fail closed
- **WHEN** `PolicyRunner` receives `NaN`/`Inf` in `quat_wxyz`, `body_rates_rad_s`, twist, or joint feedback, a near-zero quaternion (`norm_sq < 2^-20`), `JointTelemetry.active_mask` missing a configured bit, a non-zero `JointTelemetry.fault[i]` on an active joint, or an `.onnx` model emitting `NaN`/`Inf`
- **THEN** the tick returns a typed fail-closed error, resets `prev_action` to zero, and produces no `LeggedJointTargets`

### Requirement: 50 Hz `bbnav` policy supervisor with fail-closed freshness and CLI gates
`crates/bbnav` SHALL run a `50 Hz` (`20 ms`) policy supervisor over atomic `TrunkStateObservation` snapshots and an optional stamped twist (`300 ms` zero-twist deadman), staging `boot_session_epoch`-bound `LeggedJointTargets` only on `Healthy` `clock_locked` `Loaded` legged domains with fresh IMU and joint telemetry (`<= 50 ms` default). Any failure or reboot SHALL call `clear_command_mode()` and zero `prev_action`; opt-in CLI flags SHALL stay exclusive and passive by default.

#### Scenario: Healthy legged trunk emits 50 Hz LeggedJointTargets and clears commands on stale telemetry, fault, or reboot
- **WHEN** the `50 Hz` policy supervisor runs over `tokio::io::duplex` against a simulated legged MCU emitting `200 Hz` `McuTelemetry` + `JointTelemetry`, and then experiences stale IMU (`> 50 ms` companion or MCU sample age), `latest_read_ok == false`, stale `JointTelemetry` (`> 50 ms` companion age or `|telem.uptime_us - jt.uptime_us|`), an active joint fault, a non-legged domain, or an MCU reboot (`boot_session_epoch` change)
- **THEN** healthy ticks stage `CompanionMode::LeggedJointTargets` bound to the current boot session, stale twist past `300 ms` zeroes only the commanded twist while keeping policy active, and every fail-closed condition immediately calls `clear_command_mode()` and resets `prev_action` to zero

#### Scenario: Opt-in policy CLI flags validate startup before recording and reject competing producers
- **WHEN** `parse_trunk_args` and `run_trunk_session` run with default flags, with `--policy-onnx` without `--policy-config`, with `--policy-onnx` combined with `--bench-hold` or `--mavlink-udp`, or with an invalid ONNX/config file alongside `--mcap-out`
- **THEN** default startup remains strictly passive (`tx_cmds == 0`), missing paired flags or conflicting producer flags fail CLI validation, and an invalid model or config fails before creating any `.mcap` file
